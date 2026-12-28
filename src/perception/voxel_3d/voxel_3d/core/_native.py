# Package:   voxel_3d
# Filename:  _native.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Loads the compiled C++ core."""
import ctypes as ct
import os
from pathlib import Path

import numpy as np

F32 = np.ctypeslib.ndpointer(np.float32, flags='C_CONTIGUOUS')
F64 = np.ctypeslib.ndpointer(np.float64, flags='C_CONTIGUOUS')
I32 = np.ctypeslib.ndpointer(np.int32, flags='C_CONTIGUOUS')
I8 = np.ctypeslib.ndpointer(np.int8, flags='C_CONTIGUOUS')
U8 = np.ctypeslib.ndpointer(np.uint8, flags='C_CONTIGUOUS')
PTR, N, D = ct.c_void_p, ct.c_int64, ct.c_double

_SIGNATURES = {
    'vx_create': ([ct.c_int] * 3 + [D] * 4, PTR),
    'vx_destroy': ([PTR], None),
    'vx_build': ([PTR, F32, N, F32, N, F64, D, D, D, ct.c_int], None),
    'vx_load': ([PTR, U8, F32, U8, U8, N], None),
    'vx_boxes': ([PTR], ct.POINTER(ct.c_uint8)),
    'vx_state': ([PTR], ct.POINTER(ct.c_uint8)),
    'vx_ground': ([PTR], ct.POINTER(ct.c_float)),
    'vx_ground_measured': ([PTR], ct.POINTER(ct.c_uint8)),
    'vx_count': ([PTR], N),
    'vx_cloud': ([PTR, F32], None),
    'vx_raytrace': ([PTR, F64, F64, F64, N, F64, F64, I32, I32], None),
    'vx_flatten': ([PTR, D, D, D, F32, N, I8, F32, F32, F32, U8], None),
}


def _load():
    # VOXEL_3D_LIB lets the tests use a library built without colcon.
    path = os.environ.get('VOXEL_3D_LIB') or Path(__file__).with_name('libvoxel_core.so')
    lib = ct.CDLL(str(path))
    for name, (args, result) in _SIGNATURES.items():
        fn = getattr(lib, name)
        fn.argtypes, fn.restype = args, result
    return lib


lib = _load()
