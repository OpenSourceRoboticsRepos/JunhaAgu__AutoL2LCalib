#!/usr/bin/env python3
"""Summarise AutoL2LCalib runs in <out>/*/result.txt and print [demo] RESULT: PASS|FAIL.
usage: summarize.py <out_dir> [four_lidars pairs, e.g. 01 12 23 30]
T_AB maps points of LiDAR B into LiDAR A (x_A = T_AB x_B). PASS when every run gives a pose
from >= 4 valid board poses, the range-offset refinement lowers the point-to-plane RMS, and
(if the 4-LiDAR loop 0-1-2-3-0 was run) the loop closure T_01 T_12 T_23 T_30 is within
1 deg / 5 cm of identity, and boards of the same configuration agree within 1 deg / 5 cm."""
import math, os, re, sys

out = sys.argv[1]; pairs = sys.argv[2:]

def parse(path):
    txt = open(path).read()
    r = {}
    m = re.search(r'T_01:\n((?:\s+[-+0-9. ]+\n){4})', txt)
    r['T'] = [[float(v) for v in l.split()] for l in m.group(1).strip().splitlines()]
    for key, pat in [('n_data', r'n_data: (\d+)'), ('n_valid', r'n_valid: (\d+)'),
                     ('rms_init', r'rms_p2p_init_no_offset \[mm\]: ([0-9.]+)'),
                     ('rms_noff', r'rms_p2p_final_pose_no_offset \[mm\]: ([0-9.]+)'),
                     ('rms_final', r'rms_p2p_final_with_offset \[mm\]: ([0-9.]+)'),
                     ('elapsed', r'elapsed \[s\]: ([0-9.]+)')]:
        r[key] = float(re.search(pat, txt).group(1))
    r['t'] = re.search(r't_01 \[m\]: (.*)', txt).group(1)
    r['rpy'] = re.search(r'rpy_01 \[deg\]: (.*)', txt).group(1)
    r['rho0'] = re.search(r'del_rho0 \[mm\]: (.*)', txt).group(1)
    r['rho1'] = re.search(r'del_rho1 \[mm\]: (.*)', txt).group(1)
    return r

def matmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]

ok = True; res = {}
for name in sorted(os.listdir(out)):
    p = os.path.join(out, name, 'result.txt')
    if not os.path.isdir(os.path.join(out, name)) or name.startswith('.'):
        continue
    if not os.path.exists(p):
        print(f'[demo] {name}: NO RESULT (see {name}/octave.log)'); ok = False; continue
    r = parse(p); res[name] = r
    good = r['n_valid'] >= 4 and r['rms_final'] < r['rms_init']
    ok &= good
    print(f"[demo] {name}: valid {int(r['n_valid'])}/{int(r['n_data'])}  t[m] {r['t']}  rpy[deg] {r['rpy']}")
    print(f"[demo]   p2p RMS [mm]: init {r['rms_init']:.2f} -> final pose {r['rms_noff']:.2f} -> +range offsets {r['rms_final']:.2f}  ({r['elapsed']:.0f} s) {'ok' if good else 'BAD'}")
    print(f"[demo]   del_rho0 [mm]: {r['rho0']}")
    print(f"[demo]   del_rho1 [mm]: {r['rho1']}")

def rel(A, B):
    """rotation angle [deg] and translation norm [m] of inv(A) B"""
    R = [[sum(A[k][i] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    tr = R[0][0] + R[1][1] + R[2][2]
    ang = math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1) / 2))))
    return ang, math.sqrt(sum((A[i][3] - B[i][3]) ** 2 for i in range(3)))

# board consistency: same sensor configuration calibrated with different boards
groups = {}
for name in res:
    if name.startswith('config_'):
        groups.setdefault(name.rsplit('_', 1)[0], []).append(name)
for g, names in sorted(groups.items()):
    if len(names) < 2:
        continue
    worst_a = worst_t = 0.0
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            a, t = rel(res[names[i]]['T'], res[names[j]]['T'])
            worst_a, worst_t = max(worst_a, a), max(worst_t, t)
    good = worst_a < 1.0 and worst_t < 0.05
    ok &= good
    print(f"[demo] {g}: max difference between boards {', '.join(n.rsplit('_', 1)[1] for n in sorted(names))}: "
          f"rotation {worst_a:.3f} deg, translation {1000*worst_t:.1f} mm {'ok' if good else 'BAD'}")

loop = ['01', '12', '23', '30']
if all(p in pairs for p in loop):
    if all(f'four_lidars_pair{p}' in res for p in loop):
        T = [[float(i == j) for j in range(4)] for i in range(4)]
        for p in loop:
            T = matmul(T, res[f'four_lidars_pair{p}']['T'])
        tr = T[0][0] + T[1][1] + T[2][2]
        ang = math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1) / 2))))
        tn = math.sqrt(sum(T[i][3] ** 2 for i in range(3)))
        good = ang < 1.0 and tn < 0.05
        ok &= good
        print(f"[demo] four_lidars loop closure T01*T12*T23*T30: rotation {ang:.3f} deg, translation {1000*tn:.1f} mm {'ok' if good else 'BAD'}")
    else:
        ok = False
        print('[demo] four_lidars loop closure: missing pair result')
if not res:
    ok = False
print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
sys.exit(0 if ok else 1)
