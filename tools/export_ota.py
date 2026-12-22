"""PlatformIO post-build: copy compiled firmware.bin to firmware/7226_TCU_Simple_OTA.bin."""
Import('env')
from pathlib import Path
import shutil


def copy_ota_bin(source, target, env):
    src = Path(str(target[0]))
    project = Path(env['PROJECT_DIR'])
    out_dir = project / 'firmware'
    out_dir.mkdir(exist_ok=True)
    dst = out_dir / '7226_TCU_Simple_OTA.bin'
    shutil.copy2(src, dst)
    print('7226_TCU_Simple: exported OTA binary -> %s (%d bytes)' % (dst.relative_to(project), dst.stat().st_size))


env.AddPostAction('$BUILD_DIR/${PROGNAME}.bin', copy_ota_bin)
