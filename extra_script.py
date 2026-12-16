"""PlatformIO pre-build: bundle data/ into gzipped PROGMEM header AND refresh preview.html."""
Import('env')
from pathlib import Path
import sys

project = Path(env['PROJECT_DIR'])
sys.path.insert(0, str(project / 'tools'))
from package_web import generate
from build_preview import build as build_preview

raw_len, gz_len = generate(project)
preview_path = build_preview(project)
print('7226_TCU_Simple: bundled UI %d -> %d gzip bytes (+ %s)' % (raw_len, gz_len, preview_path.name))
