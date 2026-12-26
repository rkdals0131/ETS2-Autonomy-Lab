"""Windows 도시 SIL의 동기화 지점과 연속 배열을 노출하는 C ABI 래퍼."""
import ctypes as ct
from concurrent.futures import ThreadPoolExecutor
from functools import lru_cache
import json
import os
from pathlib import Path

import numpy as np

from city_strips import DEFAULT_GAME, ROOT


class Request(ct.Structure):
    _fields_ = [("slot", ct.c_int32), ("objects", ct.c_int32),
                ("t", ct.c_double), ("v", ct.c_double), ("steer", ct.c_double),
                ("previous_time", ct.c_double), ("lever", ct.c_int32), ("intent", ct.c_int32),
                ("safety_limits", ct.c_int32)]


class Details(ct.Structure):
    _fields_ = [("ids", ct.c_int64 * 32), ("count", ct.c_int64), ("measured_edge", ct.c_double)]


class State(ct.Structure):
    _fields_ = ([(k, ct.c_double) for k in "t distance x y z yaw v a hitch applied".split()]
                + [("path", ct.c_int64)]
                + [(k, ct.c_int32) for k in "collisions red emergencies done".split()]
                + [("end", ct.c_char_p)])


@lru_cache(maxsize=1)
def library():
    dll = Path(os.environ.get("CITY_VEC_DLL", ROOT / "apps/sim/build/city_vec.dll"))
    with os.add_dll_directory(str(ROOT / ".pixi/envs/default/Library/bin")):
        lib = ct.CDLL(str(dll))
    handle, count, pointer = ct.c_void_p, ct.c_int, ct.POINTER
    array = lambda dtype: np.ctypeslib.ndpointer(dtype=dtype, flags="C_CONTIGUOUS")
    signatures = {
        "create": (handle, count, count),
        "destroy": (None, handle),
        "error": (ct.c_char_p, handle),
        "configure": (count, handle, count, count, pointer(ct.c_char_p), count),
        "step": (count, handle, pointer(Request), pointer(count), pointer(ct.c_uint8)),
        "pack": (count, handle, count, count, array(np.float32), pointer(Details)),
        "sample": (count, handle, count, pointer(ct.c_char_p)),
        "scene": (count, handle, count, pointer(ct.c_char_p)),
        "submit": (count, handle, count, count, array(np.float32), array(np.float32), array(np.int32), array(np.uint8), array(np.int32)),
        "assertive": (count, handle, count),
        "branch_mode": (count, handle, count, count),
        "dashboard": (count, handle, count, pointer(ct.c_double)),
        "state": (count, handle, count, pointer(State)),
        "measures": (count, handle, count, pointer(ct.c_char_p)),
        "hard_brakes": (count, handle, count, pointer(ct.c_int32)),
        "snapshot_copy": (count, handle, count, count, ct.c_char_p, ct.c_double),
    }
    for name, (restype, *args) in signatures.items():
        f = getattr(lib, "city_vec_" + name)
        f.restype, f.argtypes = restype, args
    return lib


class CityVec:
    """슬롯은 configure한 뒤부터 실행한다. 비어 있는 슬롯은 분기 대상으로 쓸 수 있다."""

    def __init__(self, size, threads=None):
        self.lib = library()
        self.size = size
        self.rows = (Request * size)()
        self.details = (Details * size)()
        self.count = 0
        self.ptr = self.lib.city_vec_create(size, threads if threads is not None else min(size, os.cpu_count() or 1))
        if not self.ptr:
            raise RuntimeError("도시 환경 풀을 만들 수 없습니다.")

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        if self.ptr:
            self.lib.city_vec_destroy(self.ptr)
            self.ptr = None

    def _call(self, fn, *args):
        if not self.ptr:
            raise RuntimeError("이미 종료한 환경 풀입니다.")
        if fn(self.ptr, *args):
            raise RuntimeError(self.lib.city_vec_error(self.ptr).decode("utf-8", "replace"))

    def configure(self, slot, args, *, safety_limits=True, game=DEFAULT_GAME):
        """sim_city 옵션 배열을 그대로 넘긴다. --ets2-parity도 공용 C++ 해석기에서 적용한다."""
        if "--game" not in args:
            args = [*args, "--game", game]
        argv = (ct.c_char_p * len(args))(*(str(s).encode() for s in args))
        self._call(self.lib.city_vec_configure, slot, len(args), argv, int(safety_limits))
        self.count = 0

    def step_until_policy(self, *, slots=None, prepare=None):
        """슬롯을 순서대로 반환한다. 첫 장면을 만드는 동안 호출 스레드에서 정책을 준비할 수 있다."""
        if prepare is not None:
            with ThreadPoolExecutor(max_workers=1) as worker:
                ready = worker.submit(self.step_until_policy, slots=slots)
                prepare()
                return ready.result()
        n = ct.c_int()
        # 선택하지 않은 슬롯은 시계와 미제출 요청을 그대로 보관한다.
        mask = None
        if slots is not None:
            mask = (ct.c_uint8 * self.size)()
            for i in slots:
                mask[i] = 1
        self._call(self.lib.city_vec_step, self.rows, ct.byref(n), mask)
        self.count = n.value
        return [self.rows[i].slot for i in range(self.count)]

    def pack(self, host):
        """SHAPES 순서로 펼친 float32 행에 직접 쓴다. 남는 패딩 행은 호출자가 관리한다."""
        if host.ndim != 2 or host.shape[0] < self.count or not host.flags.writeable:
            raise ValueError("관측 버퍼에 요청 수만큼 쓸 수 있는 행이 필요합니다.")
        self._call(self.lib.city_vec_pack, self.count, host.shape[1], host, self.details)

    def scene(self, slot, *, sample=False):
        """대조 시험과 장면 저장용이다. 추론에는 pack을 사용한다."""
        data = ct.c_char_p()
        self._call(self.lib.city_vec_sample if sample else self.lib.city_vec_scene, slot, ct.byref(data))
        return json.loads(data.value)

    def submit_actions(self, traj, controls, lever, all_zero, intent=None):
        """대기 중인 슬롯 순서대로 궤적과 조향·가속 요청, 레버, 전 후보 탈락 여부를 제출한다."""
        n = self.count
        if intent is None:
            intent = lever
        steps = traj.shape[1] if traj.ndim == 3 else 0
        if (not n or traj.shape != (n, steps, 4) or controls.shape != (n, steps, 2)
                or lever.shape != (n,) or all_zero.shape != (n,) or intent.shape != (n,)):
            raise ValueError("응답 배열의 형태가 현재 요청과 다릅니다.")
        self._call(self.lib.city_vec_submit, n, steps, traj, controls, lever, all_zero, intent)
        self.count = 0

    def dashboard(self, slot):
        values = (ct.c_double * 3)()
        self._call(self.lib.city_vec_dashboard, slot, values)
        return dict(zip(("gear", "brake", "throttle"), values))

    def measures(self, slot):
        """분기 시점 이후의 주행 결과만 읽는다. 입력 패커와 공유하지 않는다."""
        data = ct.c_char_p()
        self._call(self.lib.city_vec_measures, slot, ct.byref(data))
        return json.loads(data.value)

    def hard_brakes(self, slot):
        count = ct.c_int32()
        self._call(self.lib.city_vec_hard_brakes, slot, ct.byref(count))
        return count.value

    def state(self, slot):
        """오차 주입 전의 평가용 차량 상태. 정책은 이 버퍼를 읽지 않는다."""
        row = State()
        self._call(self.lib.city_vec_state, slot, ct.byref(row))
        result = {k: getattr(row, k) for k, _ in row._fields_}
        result["end"] = row.end.decode("utf-8")
        return result

    def snapshot_copy(self, source, target, *, out=None, duration=0., safety_limits=None, assertive=False):
        """현재 상태를 공유하고 첫 쓰기 전에 분리한다. 이후 step_until_policy로 요청을 다시 받는다."""
        self._call(self.lib.city_vec_snapshot_copy, source, target, str(out).encode() if out else None, duration)
        if assertive:
            self._call(self.lib.city_vec_assertive, target)
        if safety_limits is not None:
            self._call(self.lib.city_vec_branch_mode, target, int(safety_limits))
        self.count = 0
