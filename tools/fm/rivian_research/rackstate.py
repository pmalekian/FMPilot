import sys
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1]))
LOGS = __import__('os').path.expanduser('~/fm-logs')
from collections import Counter
from fmlog import read
for route in sys.argv[1:]:
  import glob
  files = sorted(glob.glob(f'{LOGS}/{route}--*/rlog.zst'), key=lambda p: int(p.split('--')[2].split('/')[0]))
  rack = {0: Counter(), 4: Counter()}; acmflt = Counter(); counts = Counter()
  for f in files:
    for e in read(f, keep={"can"}):
      for c in e.can:
        if c.address == 0x390 and c.src in (0, 4) and len(c.dat) >= 5:
          rack[c.src][(c.dat[4] >> 1) & 7] += 1
        if c.address == 0x100 and c.src == 2:
          acmflt[((c.dat[3] >> 0) & 7, (c.dat[5] >> 0) & 7)] += 0  # placeholder
          counts['acm'] += 1
        if c.address == 0x100 and c.src in (4, 6):
          counts[f'0x100 bus {c.src}'] += 1
  print(f"{route}: EPAS_EacStatus primary {dict(rack[0])}, front-object {dict(rack[4])}; {dict(counts)}")
