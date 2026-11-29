from pathlib import Path
from PIL import Image
import subprocess
for n in ['track-marks-20261124-153825','route-diode-1','route-corner-1','ruler-20261124-152615']:
 for f in sorted(Path('docs/diagnostics',n).glob('field-?.png')):
  p=Path('host/build/route-test.bin');p.write_bytes(Image.open(f).resize((96,120),Image.Resampling.BILINEAR).tobytes()); print(n,f.name,subprocess.check_output(['host/build/route-view.exe',p]).decode().strip())
