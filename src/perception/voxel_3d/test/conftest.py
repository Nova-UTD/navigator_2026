# Package:   voxel_3d
# Filename:  conftest.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Uses the installed library if there is one, otherwise compiles the core for the tests."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile

PKG = Path(__file__).resolve().parents[1]


def _ensure_library():
    if 'VOXEL_3D_LIB' in os.environ:
        return
    try:
        import voxel_3d.core  # noqa: F401  (installed by colcon)
        return
    except (ImportError, OSError):
        for name in [m for m in sys.modules if m.startswith('voxel_3d')]:
            del sys.modules[name]
    out = Path(tempfile.mkdtemp(prefix='voxel_3d_')) / 'libvoxel_core.so'
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-O3', '-Wall', '-Wextra',
                    '-Werror', '-shared', '-fPIC', '-I', str(PKG / 'include'),
                    str(PKG / 'src/core/voxel_core.cpp'), '-o', str(out)], check=True)
    os.environ['VOXEL_3D_LIB'] = str(out)
    sys.path.insert(0, str(PKG))


sys.path.insert(0, str(Path(__file__).parent))
_ensure_library()
