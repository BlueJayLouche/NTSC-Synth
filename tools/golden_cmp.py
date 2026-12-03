#!/usr/bin/env python3
"""(v0.8.157) Compares two golden dumps (`golden_dump` in src/patch/engine.rs): every output the
same bits, else how far apart (largest block-mean difference relative to the output's RMS), and
the modules' times. Usage: golden_cmp.py BASE.tsv NEW.tsv [BASE2.tsv: a second run of the base
build — outputs that differ between BASE and BASE2 are not deterministic and only reported]."""
import sys, math

def load(path):
    rows, times = {}, {}
    for ln in open(path):
        f = ln.rstrip('\n').split('\t')
        if len(f) < 5:
            continue
        if f[2] == 'TIME':
            times[(f[0], f[1])] = float(f[4])
            continue
        key = tuple(f[0:4])
        n, h, s, q, blocks = int(f[4]), f[5], float(f[6]), float(f[7]), [float(x) for x in f[8].split(',')]
        rows[key] = (n, h, s, q, blocks)
    return rows, times

base, bt = load(sys.argv[1])
new, nt = load(sys.argv[2])
base2 = load(sys.argv[3])[0] if len(sys.argv) > 3 else None
noisy = {k for k in base if base2 is not None and k in base2 and base2[k][1] != base[k][1]}
same = diff = miss = 0
report = []
for k, b in sorted(base.items()):
    m = new.get(k)
    if m is None:
        miss += 1
        report.append(f"MISSING  {' '.join(k)}")
        continue
    if m[1] == b[1] and m[0] == b[0]:
        same += 1
        continue
    if m[0] != b[0]:
        rel = float('inf')
    else:
        rms = math.sqrt(max(b[3], 1e-30) / max(b[0], 1))
        rel = max(abs(x - y) for x, y in zip(b[4], m[4])) / max(rms, 1e-12)
    tag = 'NOISY  ' if k in noisy else 'DIFFERS'
    if k not in noisy:
        diff += 1
    report.append(f"{tag}  {' '.join(k)}  len {b[0]}->{m[0]}  block diff/RMS {rel:.3g}")
for k in sorted(set(new) - set(base)):
    report.append(f"NEW      {' '.join(k)}")
print('\n'.join(report))
print(f"same {same}, differ {diff}, not deterministic {len(noisy)}, missing {miss}")
# times: the modules that changed most
ch = []
for k, t in bt.items():
    if k in nt and t > 0.05:
        ch.append((nt[k] / t, k, t, nt[k]))
ch.sort()
if ch:
    print("times (new/base, ms per frame): fastest gains first")
    for r, k, t, u in ch[:15]:
        print(f"  {r:5.2f}  {k[0]} {k[1]}  {t:.2f} -> {u:.2f}")
    tb, tn = sum(c[2] for c in ch), sum(c[3] for c in ch)
    print(f"  total {tb:.1f} -> {tn:.1f} ms")
