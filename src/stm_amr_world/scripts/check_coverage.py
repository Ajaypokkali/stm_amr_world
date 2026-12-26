#!/usr/bin/env python3
"""Which floor does each CCTV really see? Ray-casts from every camera to the floor.

Prints coverage and overlap, and writes docs/cctv_coverage.png.  Needs numpy, matplotlib.
"""
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

import generate_world as g

STEP = 0.2       # grid spacing, metres
TARGET_Z = g.MARKER_Z
g.build()


def region(f, s0, s1, d0, d1):
    s, d = np.meshgrid(np.arange(s0 + STEP / 2, s1, STEP), np.arange(d0 + 0.2, d1 - 0.1, STEP))
    c, n = math.cos(f.a), math.sin(f.a)
    return np.stack([f.x + s * c - d * n, f.y + s * n + d * c], -1).reshape(-1, 2)


W = g.W
parts = {'rest room hall': region(g.G, -g.LINK - 9.8, -g.LINK, -2.8, 6.3),
         'link corridor': region(g.Z, 0, g.LINK, 0, W), 'corridor A': region(g.A, 0, g.LA, 0, W),
         'west lobby': np.concatenate([region(g.G, g.LA, g.LA + 13.8, -4.3, W),
                                       region(g.G, g.LA, g.LA + 7.2, -10.6, -4.3),
                                       region(g.G, g.LA, g.LA + 13.5, -g.DEPTH - W, -10.6)]),
         'corridor B': region(g.B, 0, g.LB, 0, W), 'corridor C': region(g.C, 0, g.LC, 0, W),
         'second wing': region(g.E, 3, g.LE, 0, W),
         'lift lobbies': np.concatenate([region(g.A, 0.7, 7.3, W, W + 6)] +
                                        [region(g.E, s, s + 7, -6, 0) for s in (6, 42, 66)])}


def sees(cam, pts):
    o = np.array([cam['x'], cam['y'], cam['z']])
    v = np.column_stack([pts, np.full(len(pts), TARGET_Z)]) - o
    cy, sy, cp, sp = math.cos(cam['yaw']), math.sin(cam['yaw']), math.cos(cam['pitch']), math.sin(cam['pitch'])
    fwd = v[:, 0] * cy + v[:, 1] * sy
    right = v[:, 0] * sy - v[:, 1] * cy
    depth, down = fwd * cp - v[:, 2] * sp, -fwd * sp - v[:, 2] * cp
    th = math.tan(cam['hfov'] / 2)
    ok = (depth > 0) & (np.abs(right) < depth * th) & (np.abs(down) < depth * th * cam['h'] / cam['w'])
    for x, y, z0, z1, lx, ly, a in g.boxes:                      # slab test against each box
        idx = np.nonzero(ok)[0]
        if not len(idx):
            break
        c, n = math.cos(a), math.sin(a)
        ox, oy = o[0] - x, o[1] - y
        ol = np.array([ox * c + oy * n, -ox * n + oy * c, o[2]])
        w = v[idx]
        dl = np.stack([w[:, 0] * c + w[:, 1] * n, -w[:, 0] * n + w[:, 1] * c, w[:, 2]], 1)
        dl = np.where(np.abs(dl) < 1e-9, 1e-9, dl)
        t0 = (np.array([-lx / 2, -ly / 2, z0]) - ol) / dl
        t1 = (np.array([lx / 2, ly / 2, z1]) - ol) / dl
        lo, hi = np.minimum(t0, t1).max(1), np.maximum(t0, t1).min(1)
        ok[idx[(lo < hi) & (hi > 0.001) & (lo < 0.999)]] = False
    return ok


names = list(parts)
pts = np.concatenate([parts[k] for k in names])
S = np.array([sees(c, pts) for c in g.cameras])
count = S.sum(0)
i = 0
for k in names:
    n = len(parts[k])
    c = count[i:i + n]
    print(f'{k:15s} seen {100 * (c > 0).mean():5.1f}%   seen by 2+ cameras {100 * (c > 1).mean():4.1f}%')
    i += n
print(f'{"TOTAL":15s} seen {100 * (count > 0).mean():5.1f}%   seen by 2+ cameras {100 * (count > 1).mean():4.1f}%')
for a in range(len(S)):
    for b in range(a + 1, len(S)):
        m2 = (S[a] & S[b]).sum() * STEP ** 2
        if m2 > 0.5:
            print(f'  cam_{a + 1} and cam_{b + 1} share {m2:.1f} m2')

fig, ax = plt.subplots(figsize=(13, 11.5))
for x, y, z0, z1, lx, ly, a in g.boxes:
    if z0 < 0.3 and z1 > 0.3:
        c, n = math.cos(a), math.sin(a)
        q = [(sx * lx / 2, sy * ly / 2) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        ax.fill([x + u * c - w * n for u, w in q], [y + u * n + w * c for u, w in q], color='#444')
ax.scatter(*pts[count == 0].T, s=5, c='#d0d0d0', marker='s', linewidths=0)
cmap = plt.get_cmap('tab20')
for k, cam in enumerate(g.cameras):
    ax.scatter(*pts[S[k]].T, s=5, color=cmap(k % 20), marker='s', linewidths=0)
ax.scatter(*pts[count > 1].T, s=7, c='red', marker='s', linewidths=0, label='seen by two cameras')
for cam in g.cameras:
    ax.annotate('', (cam['x'] + 2.6 * math.cos(cam['yaw']), cam['y'] + 2.6 * math.sin(cam['yaw'])),
                (cam['x'], cam['y']), arrowprops=dict(arrowstyle='->', lw=2))
    ax.text(cam['x'], cam['y'], str(cam['n']), ha='center', va='center', fontsize=11, weight='bold',
            bbox=dict(boxstyle='circle,pad=0.25', fc='white', ec='black'))
ax.plot(-20, W / 2, '*', ms=17, c='black', label='robot spawn')
ax.scatter([], [], s=30, c='#d0d0d0', marker='s', label='not seen')
ax.set_aspect('equal'); ax.legend(loc='lower left', fontsize=12)
ax.set_title('CCTV floor coverage (each colour is one camera)', fontsize=14)
ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.grid(alpha=0.2)
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'docs', 'cctv_coverage.png')
fig.savefig(out, dpi=100, bbox_inches='tight')
