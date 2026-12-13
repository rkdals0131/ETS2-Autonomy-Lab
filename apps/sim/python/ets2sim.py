"""ctypes wrapper over the simulator's C ABI (apps/sim/src/sim_capi.cpp), shaped like a Gymnasium
environment without depending on Gymnasium: reset() -> (obs, info), step(action) -> (obs, reward,
terminated, truncated, info). Observations are float32 numpy arrays of OBS_SIZE values (contract
C2, docs/38_policy_contract.md); info["action_mask"] is a bool array over ACTIONS. action_set
"lane" masks actions 3-6 off (scenario field lane_only).

Build the DLL first (apps/sim/README.md). The DLL depends on BehaviorTree.CPP from the pixi
environment: its Library/bin is added to the DLL search path (ETS2SIM_DLL_DIRS adds more,
separated by os.pathsep; ETS2SIM_DLL points at another ets2sim.dll).
"""
import ctypes
import os
import pathlib

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[3]
DEFAULT_DLL = ROOT / "apps" / "sim" / "build" / "ets2sim.dll"
ACTIONS = ("keep", "change_left", "change_right", "speed_up", "speed_down", "gap_shorter", "gap_longer")
OBS_SIZE = 118
ACTION_SETS = ("all", "lane")
METRICS = ("time_s", "distance_m", "mean_speed_mps", "lane_changes_started", "lane_changes_done",
           "lane_changes_interrupted", "min_ttc_s", "collisions", "offroad_frames", "reward",
           "decisions", "control_steps", "lane_index", "set_speed_mps", "time_gap_s", "speed_mps",
           "out_of_right_s", "keep_right_s", "signal_idle_s", "setting_actions", "speed_limit_mps",
           "set_speed_ceiling_mps", "follower_braking_mps", "peak_follower_braking_mps2", "accel_variation_mps2",
           "traffic_delay_s", "traffic_vehicle_s", "last_start_s", "last_start_m", "last_done_s", "last_done_m")
POLICIES = {"external": 0, "behavior_tree": 1, "idm_mobil": 2}

_lib = None
_dll_dirs = []


def load(path=None):
    """Loads (once) and returns the DLL with its function signatures set."""
    global _lib
    if _lib is not None:
        return _lib
    path = pathlib.Path(path or os.environ.get("ETS2SIM_DLL") or DEFAULT_DLL).resolve()
    dirs = [ROOT / ".pixi" / "envs" / "default" / "Library" / "bin", path.parent]
    dirs += [pathlib.Path(d) for d in os.environ.get("ETS2SIM_DLL_DIRS", "").split(os.pathsep) if d]
    for d in dirs:
        if d.is_dir() and hasattr(os, "add_dll_directory"):
            _dll_dirs.append(os.add_dll_directory(str(d)))
    lib = ctypes.CDLL(str(path))
    c = ctypes
    lib.sim_create.restype = c.c_void_p
    lib.sim_create.argtypes = [c.c_int, c.c_char_p]
    lib.sim_last_error.restype = c.c_char_p
    lib.sim_destroy.argtypes = [c.c_void_p]
    lib.sim_obs_size.restype = c.c_int
    lib.sim_action_count.restype = c.c_int
    lib.sim_action_name.restype = c.c_char_p
    lib.sim_action_name.argtypes = [c.c_int]
    lib.sim_set.argtypes = [c.c_void_p, c.c_char_p, c.c_double]
    lib.sim_reset.argtypes = [c.c_void_p, c.c_ulonglong, c.c_int, c.POINTER(c.c_float), c.POINTER(c.c_ubyte)]
    lib.sim_reset_with_lead.argtypes = [*lib.sim_reset.argtypes, c.POINTER(c.c_double), c.c_int]
    lib.sim_step.argtypes = [c.c_void_p, c.c_int, c.POINTER(c.c_float), c.POINTER(c.c_ubyte), c.POINTER(c.c_double),
                             c.POINTER(c.c_int), c.POINTER(c.c_int)]
    lib.sim_step_with_limits.argtypes = [*lib.sim_step.argtypes, c.c_double, c.c_double]
    lib.sim_metrics.argtypes = [c.c_void_p, c.POINTER(c.c_double), c.c_int]
    lib.sim_teacher_action.argtypes = [c.c_void_p]
    lib.sim_idm_mobil_action.argtypes = [c.c_void_p]
    if lib.sim_obs_size() != OBS_SIZE or lib.sim_action_count() != len(ACTIONS):
        raise RuntimeError("ets2sim.dll does not match this wrapper (observation or action count)")
    _lib = lib
    return lib


class SimError(RuntimeError):
    pass


class Ets2SimEnv:
    """One simulator. policy "external": step(action) applies the action; "behavior_tree": the
    repo's behavior tree drives and step()'s action is ignored (the baseline); "idm_mobil": the
    second baseline (IDM+MOBIL through the action interface, keeps right), action ignored.
    info["teacher_action"] after step(): the decision in policy terms (the tree's lane change wish,
    IDM+MOBIL's action, or the caller's action); 0 after reset.
    scenario: preset id (0 default, 1 two lanes, 2 four lanes dense, 3 empty, 4 randomized from
    the seed); overrides: scenario fields by name (sim_capi.cpp), e.g. lanes=2, episode_s=120.
    action_set: "all" or "lane" (actions 3-6 always masked, docs/38)."""

    def __init__(self, policy="external", scenario=0, behavior_tree=None, dll=None, action_set="all", **overrides):
        self._lib = load(dll)
        tree = str(behavior_tree).encode() if behavior_tree else None
        if policy not in POLICIES:
            raise ValueError(f"policy must be one of {sorted(POLICIES)}")
        self.policy = policy
        self._h = self._lib.sim_create(POLICIES[policy], tree)
        if not self._h:
            raise SimError(self._lib.sim_last_error().decode())
        self.scenario = scenario
        self.observation_size = OBS_SIZE
        self.action_count = len(ACTIONS)
        self._obs = (ctypes.c_float * OBS_SIZE)()
        self._mask = (ctypes.c_ubyte * len(ACTIONS))()
        self._metrics = (ctypes.c_double * len(METRICS))()
        self._seed = 0
        if action_set not in ACTION_SETS:
            raise ValueError(f"action_set must be one of {ACTION_SETS}")
        self.action_set = action_set
        if action_set == "lane":
            self.set("lane_only", 1)
        for key, value in overrides.items():
            self.set(key, value)

    def set(self, key, value):
        """A scenario field for the following resets."""
        self._check(self._lib.sim_set(self._h, key.encode(), float(value)))

    def reset(self, seed=None, options=None):
        options = dict(options or {})
        scenario = options.pop("scenario", self.scenario)
        trace = options.pop("lead_trace_mps", None)
        for key, value in options.items():
            self.set(key, value)
        if seed is None:
            seed = self._seed + 1
        self._seed = int(seed)
        args = self._h, self._seed, int(scenario), self._obs, self._mask
        if trace is not None and len(trace):
            speeds = (ctypes.c_double * len(trace))(*trace)
            self._check(self._lib.sim_reset_with_lead(*args, speeds, len(trace)))
        else:
            self._check(self._lib.sim_reset(*args))
        return self._observation(), self._info()

    def step(self, action, *, cruise_cap_mps=None, accel_cap_mps2=None):
        """Limit cruise or acceleration for this decision, releasing at the start of a merge."""
        reward = ctypes.c_double()
        terminated = ctypes.c_int()
        truncated = ctypes.c_int()
        args = (self._h, int(action), self._obs, self._mask, ctypes.byref(reward),
                ctypes.byref(terminated), ctypes.byref(truncated))
        if cruise_cap_mps is None and accel_cap_mps2 is None:
            self._check(self._lib.sim_step(*args))
        else:
            self._check(self._lib.sim_step_with_limits(*args,
                        np.inf if cruise_cap_mps is None else cruise_cap_mps,
                        np.inf if accel_cap_mps2 is None else accel_cap_mps2))
        return self._observation(), reward.value, bool(terminated.value), bool(truncated.value), self._info()

    def teacher_action(self):
        """The last step's decision in policy terms (sim.hpp Sim::teacher_action)."""
        return int(self._lib.sim_teacher_action(self._h))

    def idm_mobil_action(self):
        """What the IDM+MOBIL baseline would do now (any policy)."""
        return int(self._lib.sim_idm_mobil_action(self._h))

    def action_mask(self):
        return np.frombuffer(self._mask, dtype=np.uint8).astype(bool)

    def metrics(self):
        n = self._lib.sim_metrics(self._h, self._metrics, len(METRICS))
        return dict(zip(METRICS[:n], self._metrics[:n]))

    def close(self):
        if self._h:
            self._lib.sim_destroy(self._h)
            self._h = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    def _observation(self):
        return np.frombuffer(self._obs, dtype=np.float32).copy()

    def _info(self):
        return {"action_mask": self.action_mask(), "metrics": self.metrics(), "teacher_action": self.teacher_action()}

    def _check(self, status):
        if status:
            raise SimError(self._lib.sim_last_error().decode())
