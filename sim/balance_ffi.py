"""ctypes bridge to firmware/lib/balance/balance.c.

The C controller is compiled into a shared library (with `python -m ziglang cc`,
installed by requirements.txt) whenever balance.c/.h is newer than the library,
so editing the firmware controller and re-running the sim is all it takes.
"""
from __future__ import annotations

import ctypes as C
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC_DIR = ROOT / "firmware" / "lib" / "balance"
BUILD_DIR = Path(__file__).resolve().parent / "build"

if sys.platform == "win32":
    LIB_NAME = "balance.dll"
elif sys.platform == "darwin":
    LIB_NAME = "libbalance.dylib"
else:
    LIB_NAME = "libbalance.so"

MODE_NAMES = {0: "IDLE", 1: "ARMING", 2: "BALANCE", 3: "FALLEN"}


class Params(C.Structure):
    _fields_ = [
        ("dt", C.c_float), ("speed_div", C.c_int32), ("pos_div", C.c_int32),
        ("filter_tau", C.c_float),
        ("kp", C.c_float), ("ki", C.c_float), ("kd", C.c_float),
        ("angle_i_max", C.c_float), ("theta_trim", C.c_float),
        ("theta_max", C.c_float), ("u_max", C.c_float),
        ("kv", C.c_float), ("kvi", C.c_float), ("speed_i_max", C.c_float),
        ("speed_window", C.c_float), ("windup_hold_v", C.c_float),
        ("kx", C.c_float), ("hold_v_max", C.c_float),
        ("kh", C.c_float), ("steer_max", C.c_float),
        ("drive_v_max", C.c_float), ("drive_accel", C.c_float),
        ("turn_rate_max", C.c_float),
        ("wheel_radius", C.c_float), ("track_width", C.c_float),
        ("counts_per_rev", C.c_float),
        ("arm_angle", C.c_float), ("arm_time", C.c_float), ("tilt_cutoff", C.c_float),
    ]


class Input(C.Structure):
    _fields_ = [
        ("gyro_pitch", C.c_float), ("acc_fwd", C.c_float), ("acc_up", C.c_float),
        ("enc_left", C.c_int32), ("enc_right", C.c_int32),
        ("drive_v", C.c_float), ("drive_turn", C.c_float),
        ("arm", C.c_int32), ("disarm", C.c_int32),
    ]


class Output(C.Structure):
    _fields_ = [
        ("motor_left", C.c_float), ("motor_right", C.c_float), ("mode", C.c_int32),
        ("pitch", C.c_float), ("pitch_acc", C.c_float), ("x", C.c_float),
        ("v", C.c_float), ("heading", C.c_float), ("theta_target", C.c_float),
        ("v_target", C.c_float), ("x_home", C.c_float),
    ]


def _build(lib_path: Path) -> None:
    BUILD_DIR.mkdir(exist_ok=True)
    tmp = lib_path.with_name(f"tmp{os.getpid()}_{lib_path.name}")
    cmd = [sys.executable, "-m", "ziglang", "cc", "-shared", "-O2", "-std=c99",
           "-DBAL_BUILD_DLL", f"-I{SRC_DIR}", str(SRC_DIR / "balance.c"), "-o", str(tmp)]
    print("[build]", " ".join(cmd[2:]))
    subprocess.run(cmd, check=True)
    try:
        os.replace(tmp, lib_path)  # atomic; parallel sims never see a half-written file
    except PermissionError:        # another process has it loaded (Windows) - it was built too
        pass
    for f in BUILD_DIR.glob(f"tmp{os.getpid()}_*"):
        try:
            f.unlink()
        except OSError:
            pass


def load_library() -> C.CDLL:
    lib_path = BUILD_DIR / LIB_NAME
    sources = [SRC_DIR / "balance.c", SRC_DIR / "balance.h"]
    if not lib_path.exists() or lib_path.stat().st_mtime < max(s.stat().st_mtime for s in sources):
        _build(lib_path)
    lib = C.CDLL(str(lib_path))
    lib.bal_default_params.argtypes = [C.POINTER(Params)]
    lib.bal_init.argtypes = [C.c_void_p]
    lib.bal_step.argtypes = [C.c_void_p, C.POINTER(Params), C.POINTER(Input), C.POINTER(Output)]
    for name, struct in (("params", Params), ("input", Input), ("output", Output)):
        fn = getattr(lib, f"bal_sizeof_{name}")
        fn.restype = C.c_int32
        if fn() != C.sizeof(struct):
            raise RuntimeError(f"bal_{name}_t is {fn()} bytes in C but {C.sizeof(struct)} in "
                               f"balance_ffi.py - update the Python mirror of the struct")
    lib.bal_sizeof_state.restype = C.c_int32
    return lib


class Controller:
    """One instance of the C controller (state + params)."""

    _lib: C.CDLL | None = None

    def __init__(self, **overrides: float):
        if Controller._lib is None:
            Controller._lib = load_library()
        self.lib = Controller._lib
        self.params = Params()
        self.lib.bal_default_params(C.byref(self.params))
        for k, v in overrides.items():
            if not hasattr(self.params, k):
                raise KeyError(f"unknown controller parameter {k!r}")
            setattr(self.params, k, v)
        self._state = C.create_string_buffer(self.lib.bal_sizeof_state())
        self.inp = Input()
        self.out = Output()
        self.reset()

    def reset(self) -> None:
        self.lib.bal_init(self._state)

    def step(self) -> Output:
        self.lib.bal_step(self._state, C.byref(self.params), C.byref(self.inp), C.byref(self.out))
        self.inp.arm = 0
        self.inp.disarm = 0
        return self.out
