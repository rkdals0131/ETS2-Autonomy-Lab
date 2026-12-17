"""V3의 고정 입력 배열과 공용 C++ 관측 패커 호출."""
import ctypes as ct
from functools import lru_cache
import json
import math

import numpy as np


TIMES = np.arange(1, 17) * .5
P0_SHAPES = dict(ego_hist=(5, 10), prev_plan=(16, 5), prev_valid=(16,), rig_bodies=(4, 10),
              map=(96, 10, 11), map_attr=(96, 10), signals=(24, 12), signal_type=(24,),
              agents=(32, 5, 11), agent_attr=(32, 12), poses=(157, 3))
# Preserve the metre grid, including the rear overhang and the entire 260 m horizon.
SHAPES = dict(P0_SHAPES, corridor=(291, 16), corridor_meta=(5,))
WIDTH = sum(math.prod(shape) for shape in SHAPES.values())


def views(buffer):
    """고정 메모리와 일반 배열에서 같은 순서로 장면 행을 나눈다."""
    result = {}
    start = 0
    for key, shape in SHAPES.items():
        end = start + math.prod(shape)
        result[key] = buffer[..., start:end].reshape(*buffer.shape[:-1], *shape)
        start = end
    return result


@lru_cache(maxsize=1)
def _packer():
    from mppi import native

    lib = native.load()
    if lib is None:
        raise RuntimeError("V3 관측에 mppi_world.dll이 필요합니다. pixi run test-city로 빌드하세요.")
    pack = lib.v3_observe
    pack.argtypes = [ct.c_char_p, np.ctypeslib.ndpointer(np.float32, ndim=1, flags=("C_CONTIGUOUS", "WRITEABLE")),
                     ct.c_size_t, ct.POINTER(ct.c_int64), ct.c_char_p, ct.c_size_t]
    pack.restype = ct.c_int
    return pack


# 녹화나 교사 장면에 포함될 수 있는 미래 정답은 전송하지 않는다.
_HISTORY = ("t", "stamp_s", "pose", "ego", "objects")
_SCENE = (*_HISTORY, "objects_past", "blinker_state", "route", "lanes", "speed_limits", "curves",
          "junctions", "goal", "lights", "semaphores", "stop")


def observe(raw, previous=(), plan=None, *, road_input=True, buffer=None):
    """단건 요청과 저장된 관측 이력을 도시 풀과 같은 형식으로 패킹한다."""
    if buffer is None:
        buffer = np.empty(WIDTH, np.float32)
    scene = {k: raw[k] for k in _SCENE if k in raw}
    history = [{k: s[k] for k in _HISTORY if k in s} for s in previous]
    if plan is not None:
        old, path = plan
        plan = [dict(t=old["t"], pose=old["pose"]), path]
    data = json.dumps(dict(scene=scene, previous=history, plan=plan, road_input=road_input),
                      separators=(",", ":"), allow_nan=False, default=lambda v: v.tolist()).encode()
    ids, error = (ct.c_int64 * 32)(), ct.create_string_buffer(512)
    count = _packer()(data, buffer, buffer.size, ids, error, len(error))
    if count < 0:
        raise ValueError(error.value.decode("utf8", "replace"))
    obs = views(buffer)
    if not road_input:
        obs = {k: obs[k] for k in P0_SHAPES}
    return obs, [str(x) for x in ids[:count]]
