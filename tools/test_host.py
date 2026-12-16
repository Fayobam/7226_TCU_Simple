"""Run 7226_TCU_Simple host Unity tests using g++ (no ESP32 required)."""
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / '.pio' / 'host-tests'
OUT.mkdir(parents=True, exist_ok=True)

compiler = shutil.which('g++') or str(Path.home() / 'scoop/apps/gcc/current/bin/g++.exe')
unity_candidates = [
    ROOT / '.pio/libdeps/native/Unity/src',
    ROOT.parent / '7226_TCU_Core/.pio/libdeps/native/Unity/src',
]
unity = next((p for p in unity_candidates if (p / 'unity.c').is_file()), None)
if unity is None:
    sys.exit('Unity not found. Run: pio test -e native')

binary = OUT / 'test_gearbox.exe'
cmd = [
    compiler, '-std=c++17', '-DUNIT_TEST', '-Wall', '-Wextra', '-O2',
    f'-I{ROOT / "src"}',
    f'-I{ROOT / "test" / "stubs"}',
    f'-I{unity}',
    str(ROOT / 'src' / 'SpeedMath.cpp'),
    str(ROOT / 'src' / 'Gearbox.cpp'),
    str(ROOT / 'test' / 'test_gearbox' / 'test_main.cpp'),
    str(unity / 'unity.c'),
    '-o', str(binary),
]
subprocess.run(cmd, check=True)
subprocess.run([str(binary)], check=True)
