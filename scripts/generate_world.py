#!/usr/bin/env python3
"""Generates worlds/world_university.sdf - the floor from the portrait walkthrough video.

Run:  python3 scripts/generate_world.py
Only needs matplotlib (used to turn label text into outlines).

HOW IT WORKS
  Every corridor is a Frame: an origin plus a heading. Inside a frame you place
  things with (s, d):  s = metres along the corridor, d = metres to its left.
  So "door 5 m down on the left" is the same call for a corridor at any angle.
"""
import math
import os

from matplotlib.figure import Figure
from matplotlib.font_manager import FontProperties
from matplotlib.textpath import TextPath

# ---------------------------------------------------------------- tunables
H = 3.0          # wall height
T = 0.15         # wall thickness
W = 2.8          # corridor width (about 4 floor tiles)
DOOR = 1.4       # doorway width (left open so the robot can drive in)
DOOR_H = 2.2
SILL = 0.95      # half-wall height on the courtyard side
L = 34.0         # length of each side of the triangular courtyard

CAM_Z = 2.85     # CCTV height, just under the 3.0 m ceiling
MARKER_Z = 0.2   # height of the robot's top marker; coverage is worked out here
CAM_PX = 800     # CCTV image width in pixels
CAM_HZ = 10      # CCTV frame rate
GLASS_FLAG = 2   # visibility flag carried only by glass panes

WALL = (0.90, 0.85, 0.74)
SKIRT = (0.93, 0.91, 0.86)
WOOD = (0.62, 0.29, 0.10)
MARBLE = (0.52, 0.47, 0.41)
DARK = (0.06, 0.07, 0.10)
RED = (0.75, 0.07, 0.07)
GREEN = (0.03, 0.20, 0.13)
LOCKER = (0.68, 0.58, 0.46)
STEEL = (0.60, 0.62, 0.65)
SIGN = (0.45, 0.04, 0.08)
BLUE = (0.05, 0.12, 0.45)
WHITE = (1, 1, 1)

boxes = []       # (x, y, z0, z1, length, width, yaw) of every solid box, for check_coverage.py
models = []      # finished <model> strings
_cur = None      # visuals/collisions of the model being built
_n = 0


# ---------------------------------------------------------------- SDF helpers
def begin():
    global _cur
    _cur = []


def end(name):
    models.append(f'    <model name="{name}">\n      <static>true</static>\n'
                  f'      <link name="link">\n' + ''.join(_cur) +
                  '      </link>\n    </model>\n')


def material(c, glow=0.0):
    r, g, b = c
    e = f'<emissive>{r*glow:.3f} {g*glow:.3f} {b*glow:.3f} 1</emissive>' if glow else ''
    return (f'<material><ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient>'
            f'<diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>'
            f'<specular>0.05 0.05 0.05 1</specular>{e}</material>')


def emit(geom, pose, color, collide=True, glow=0.0):
    global _n
    _n += 1
    p = ' '.join(f'{v:.4f}' for v in pose)
    if collide:
        _cur.append(f'        <collision name="c{_n}"><pose>{p}</pose>'
                    f'<geometry>{geom}</geometry></collision>\n')
    _cur.append(f'        <visual name="v{_n}"><pose>{p}</pose>'
                f'<geometry>{geom}</geometry>{material(color, glow)}</visual>\n')


class Frame:
    def __init__(self, x, y, deg):
        self.x, self.y, self.a = x, y, math.radians(deg)

    def pt(self, s, d):
        c, n = math.cos(self.a), math.sin(self.a)
        return self.x + s * c - d * n, self.y + s * n + d * c

    def box(self, s, d, z, ls, ld, lz, color, collide=True, glow=0.0):
        """Box centred at (s, d), standing on height z."""
        x, y = self.pt(s, d)
        boxes.append((x, y, z, z + lz, ls, ld, self.a))
        emit(f'<box><size>{ls:.3f} {ld:.3f} {lz:.3f}</size></box>',
             (x, y, z + lz / 2, 0, 0, self.a), color, collide, glow)


G = Frame(0, 0, 0)   # plain world coordinates


def seg(f, a, b, z0=0.0, z1=H, color=WALL, t=T):
    """Straight wall between two (s, d) points of a frame."""
    (x0, y0), (x1, y1) = f.pt(*a), f.pt(*b)
    ln = math.hypot(x1 - x0, y1 - y0)
    if ln < 0.02:
        return
    boxes.append(((x0 + x1) / 2, (y0 + y1) / 2, z0, z1, ln + t, t, math.atan2(y1 - y0, x1 - x0)))
    emit(f'<box><size>{ln + t:.3f} {t:.3f} {z1 - z0:.3f}</size></box>',
         ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2, 0, 0,
          math.atan2(y1 - y0, x1 - x0)), color)


def wall_with_doors(f, a, b, doors=(), inside=1):
    """Wall a->b. doors = distances from a to each door centre.
    inside = +1/-1: the side (left/right of a->b) the open door leaf swings to."""
    (x0, y0), (x1, y1) = f.pt(*a), f.pt(*b)
    g = Frame(x0, y0, math.degrees(math.atan2(y1 - y0, x1 - x0)))
    ln = math.hypot(x1 - x0, y1 - y0)
    p = 0.0
    for c in sorted(doors):
        seg(g, (p, 0), (c - DOOR / 2 - T / 2, 0))
        seg(g, (c - DOOR / 2, 0), (c + DOOR / 2, 0), DOOR_H, H)
        g.box(c - DOOR / 2 + 0.03, inside * (DOOR / 2 + 0.1), 0, 0.05, DOOR, DOOR_H - 0.02, WOOD)
        p = c + DOOR / 2 + T / 2
    seg(g, (p, 0), (ln, 0))


def courtyard_side(f, s0, s1, d, step=4.0):
    """Half wall + pillars + lintel: the big openings facing the courtyard."""
    seg(f, (s0, d), (s1, d), 0, SILL)
    seg(f, (s0, d), (s1, d), 2.4, H)
    n = max(1, round((s1 - s0) / step))
    for i in range(n + 1):
        f.box(s0 + (s1 - s0) * i / n, d, 0, 0.4, 0.3, H, SKIRT)


def pillars_open(f, s0, s1, d, step=4.0):
    """Pillars + lintel, open at floor level (terrace openings)."""
    seg(f, (s0, d), (s1, d), 2.6, H)
    n = max(1, round((s1 - s0) / step))
    for i in range(n + 1):
        f.box(s0 + (s1 - s0) * i / n, d, 0, 0.45, 0.35, H, SKIRT)


# ---------------------------------------------------------------- labels
# Each label is one PNG on a thin board. (Extruded 3D text via <polyline> looks
# neater on paper, but Gazebo's triangulator crashes on letter shapes.)
FONT = FontProperties(family='DejaVu Sans', weight='bold')
TEX = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds', 'labels')


def texture(text, w, h, fg, bg):
    """Draw text centred on a w x h metre board, return the path the SDF uses."""
    name = ''.join(ch if ch.isalnum() else '_' for ch in text.lower())
    name += '_floor.png' if h > 0.5 else '_sign.png'
    ppm = 90 if h > 0.5 else 260
    fig = Figure(figsize=(w * ppm / 100, h * ppm / 100), dpi=100, facecolor=bg)
    lines = text.count('\n') + 1
    size = 0.62 * h / lines * ppm * 0.72
    fig.text(0.5, 0.48, text, color=fg, fontproperties=FONT, fontsize=size,
             ha='center', va='center', linespacing=1.15)
    os.makedirs(TEX, exist_ok=True)
    fig.savefig(os.path.join(TEX, name), facecolor=bg)
    return 'labels/' + name


def textured(geom, pose, tex, glow):
    global _n
    _n += 1
    p = ' '.join(f'{v:.4f}' for v in pose)
    e = f'<emissive_map>{tex}</emissive_map>' if glow else ''
    _cur.append(f'        <visual name="v{_n}"><pose>{p}</pose><geometry>{geom}</geometry>'
                f'<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>'
                f'<pbr><metal><albedo_map>{tex}</albedo_map>{e}<roughness>1</roughness><metalness>0</metalness>'
                f'</metal></pbr></material></visual>\n')


def text_width(text, line_h):
    return max(TextPath((0, 0), t, size=line_h, prop=FONT).get_extents().width for t in text.split('\n'))


def door_sign(f, s, d, text, face, z=2.55, color=SIGN):
    """Board above a door. face = heading (deg, in frame f) the board looks towards."""
    h = 0.36
    w = text_width(text, 0.62 * h) + 0.2
    x, y = f.pt(s, d)
    a = f.a + math.radians(face)
    textured(f'<box><size>0.04 {w:.3f} {h}</size></box>',
             (x + math.cos(a) * 0.10, y + math.sin(a) * 0.10, z, 0, 0, a),
             texture(text, w, h, 'white', color), True)


def floor_label(x, y, text, size=0.8):
    """Large text lying on the floor: makes the top view readable."""
    n = text.count('\n') + 1
    h = size * 1.45 * n
    w = text_width(text, 0.62 * h / n) + 0.4
    textured(f'<plane><normal>0 0 1</normal><size>{w:.3f} {h:.3f}</size></plane>',
             (x, y, 0.006, 0, 0, 0), texture(text, w, h, '#1a1a59', '#e6e0d0'), False)


# ---------------------------------------------------------------- building blocks
def room(f, s0, s1, side, depth, doors, name, floor=None):
    """Room on the left (side=+1, corridor edge d=W) or right (side=-1, edge d=0)."""
    global _n
    e = W if side > 0 else 0.0
    b = e + side * depth
    begin()
    wall_with_doors(f, (s0, e), (s1, e), [x - s0 for x in doors], side)
    seg(f, (s0, e), (s0, b))
    seg(f, (s1, e), (s1, b))
    seg(f, (s0, b), (s1, b))
    for x in doors:
        door_sign(f, x, e, name, -90 * side)
    cx, cy = f.pt((s0 + s1) / 2, (e + b) / 2)
    floor_label(cx, cy, floor or name.replace(' ', '\n', 1), 0.75)
    end(slug(name))


_used = {}


def slug(t):
    s = ''.join(ch if ch.isalnum() else '_' for ch in t.lower()).strip('_')
    _used[s] = _used.get(s, 0) + 1
    return s if _used[s] == 1 else f'{s}_{_used[s]}'


def stairs(f, s0, s1, d0, side, steps=8):
    """Flight across s0..s1, climbing away from the corridor. Solid steps."""
    for i in range(steps):
        f.box((s0 + s1) / 2, d0 + side * (0.15 + 0.3 * i), 0, s1 - s0, 0.3, 0.16 * (i + 1), (0.12, 0.12, 0.13))


def lift_lobby(f, s0, s1, side, depth, n, lifts_at_start=True):
    """Recess off a corridor: two lifts on one side wall, stairs at the back."""
    e = W if side > 0 else 0.0
    b = e + side * depth
    begin()
    seg(f, (s0, e), (s0, b))
    seg(f, (s1, e), (s1, b))
    seg(f, (s0, b), (s1, b))
    ws, k = (s0, 1) if lifts_at_start else (s1, -1)
    f.box(ws + k * 0.15, e + side * 2.6, 0, 0.12, 5.0, H, MARBLE)
    for i in (0, 1):
        dd = e + side * (1.5 + 2.2 * i)
        f.box(ws + k * 0.23, dd, 0, 0.06, 1.25, 2.25, DARK)
        f.box(ws + k * 0.27, dd, 0.05, 0.03, 0.95, 2.05, STEEL, False)
        door_sign(f, ws + k * 0.16, dd, f'LIFT {i + 1}', 0 if k > 0 else 180, z=2.6)
    lo, hi = (s0 + 2.6, s1 - 0.4) if lifts_at_start else (s0 + 0.4, s1 - 2.6)
    stairs(f, lo, hi, b - side * 2.6, side)
    door_sign(f, (lo + hi) / 2, b, 'STAIRS', -90 * side, z=2.7)
    x, y = f.pt((s0 + s1) / 2, e + side * 2.6)
    floor_label(x, y, 'LIFTS', 0.7)
    end(f'lift_lobby_{n}')


def bin_(f, s, d, c=GREEN):
    f.box(s, d, 0, 0.45, 0.45, 0.85, c)


def hose(f, s, side):
    e = W if side > 0 else 0.0
    f.box(s, e - side * 0.13, 0.7, 0.8, 0.12, 1.2, RED, False)


def extinguisher(f, s, side):
    e = W if side > 0 else 0.0
    f.box(s, e - side * 0.15, 0.8, 0.15, 0.15, 0.5, RED, False)


def board(f, s, side, c=BLUE, w=1.4):
    e = W if side > 0 else 0.0
    f.box(s, e - side * 0.10, 1.1, w, 0.04, 1.0, c, False)


def glass_partition(f, s0, s1, d, panel=2.0):
    """Framed glazing. The panes carry visibility flag GLASS_FLAG and nothing else does,
    so a sensor can be told to see through them (see README, 'Glass')."""
    global _n
    seg(f, (s0, d), (s1, d), 0, 0.10, STEEL, 0.08)
    seg(f, (s0, d), (s1, d), 2.4, H)
    n = max(1, round((s1 - s0) / panel))
    for i in range(n + 1):
        f.box(s0 + (s1 - s0) * i / n, d, 0, 0.08, 0.08, 2.4, STEEL)
    ln, (x, y) = s1 - s0, f.pt((s0 + s1) / 2, d)
    for tag, z0, z1, t, rgba in (('glass', 0.10, 2.4, 0.02, '0.45 0.75 0.85 0.30'),
                                 ('glass_marking', 1.05, 1.15, 0.025, '0.95 0.95 0.95 0.9')):
        _n += 1
        pose = f'{x:.4f} {y:.4f} {(z0 + z1) / 2:.3f} 0 0 {f.a:.4f}'
        geom = f'<geometry><box><size>{ln:.3f} {t} {z1 - z0:.3f}</size></box></geometry>'
        if tag == 'glass':
            _cur.append(f'        <collision name="glass_c{_n}"><pose>{pose}</pose>{geom}</collision>\n')
        _cur.append(f'        <visual name="{tag}_{_n}"><pose>{pose}</pose>{geom}'
                    f'<visibility_flags>{GLASS_FLAG}</visibility_flags>'
                    f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>'
                    f'<specular>0.9 0.9 0.9 1</specular></material></visual>\n')


def bench(f, s, d):
    f.box(s, d, 0.40, 1.6, 0.42, 0.06, STEEL)
    for ds in (-0.65, 0.65):
        f.box(s + ds, d, 0, 0.06, 0.38, 0.40, DARK)


cameras = []


def cctv(f, s, d, yaw, near, far, hfov=50):
    """Ceiling camera covering the floor from `near` to `far` metres ahead."""
    n = len(cameras) + 1
    z = CAM_Z
    x, y = f.pt(s, d)
    a = math.atan2(math.sin(f.a + math.radians(yaw)), math.cos(f.a + math.radians(yaw)))
    drop = z - MARKER_Z
    lo, hi = math.atan(drop / near), math.atan(drop / far)
    pitch, vf, hf = (lo + hi) / 2, lo - hi, math.radians(hfov)
    w = CAM_PX
    h = int(round(w * math.tan(vf / 2) / math.tan(hf / 2) / 8) * 8)
    cameras.append(dict(n=n, x=x, y=y, z=z, pitch=pitch, yaw=a, hfov=hf, w=w, h=h, near=near, far=far))
    m = material
    models.append(f'''    <model name="cctv_{n}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z} 0 {pitch:.4f} {a:.4f}</pose>
      <link name="link">
        <visual name="body"><pose>-0.13 0 0 0 0 0</pose><geometry><box><size>0.24 0.10 0.10</size></box></geometry>{m((0.95, 0.95, 0.95))}</visual>
        <visual name="lens"><pose>-0.005 0 0 0 1.5708 0</pose><geometry><cylinder><radius>0.035</radius><length>0.02</length></cylinder></geometry>{m((0.02, 0.02, 0.02))}</visual>
        <sensor name="camera" type="camera">
          <pose>0.02 0 0 0 0 0</pose>
          <topic>/cctv/cam_{n}/image</topic>
          <update_rate>{CAM_HZ}</update_rate>
          <always_on>1</always_on>
          <camera>
            <horizontal_fov>{hf:.4f}</horizontal_fov>
            <image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>
            <clip><near>0.05</near><far>60</far></clip>
          </camera>
        </sensor>
      </link>
    </model>
''')


def walker(n, points, speed):
    """Animated person walking the points in a loop. Actors have no collision in Gazebo."""
    pts = [f.pt(s, d) for f, s, d in points]
    legs = list(zip(pts, pts[1:] + pts[:1]))
    yaws, prev = [], 0.0
    for (x0, y0), (x1, y1) in legs:
        a = math.atan2(y1 - y0, x1 - x0)
        while a - prev > math.pi:
            a -= 2 * math.pi
        while a - prev < -math.pi:
            a += 2 * math.pi
        yaws.append(a)
        prev = a
    t, wp = 0.0, ''
    last = legs[-1][1]
    for i, ((p0, p1), a) in enumerate(zip(legs, yaws)):
        wp += f'          <waypoint><time>{t:.2f}</time><pose>{p0[0]:.3f} {p0[1]:.3f} 1.0 0 0 {a:.4f}</pose></waypoint>\n'
        t += math.dist(p0, p1) / speed
        wp += f'          <waypoint><time>{t:.2f}</time><pose>{p1[0]:.3f} {p1[1]:.3f} 1.0 0 0 {a:.4f}</pose></waypoint>\n'
        t += 0.8                                   # time to turn on the spot
    end_yaw = yaws[0]
    while end_yaw - yaws[-1] > math.pi:
        end_yaw -= 2 * math.pi
    while end_yaw - yaws[-1] < -math.pi:
        end_yaw += 2 * math.pi
    wp += f'          <waypoint><time>{t:.2f}</time><pose>{last[0]:.3f} {last[1]:.3f} 1.0 0 0 {end_yaw:.4f}</pose></waypoint>\n'
    models.append(f'''    <actor name="person_{n}">
      <skin><filename>meshes/walk.dae</filename><scale>1.0</scale></skin>
      <animation name="walk"><filename>meshes/walk.dae</filename><interpolate_x>true</interpolate_x></animation>
      <script>
        <loop>true</loop>
        <delay_start>0</delay_start>
        <auto_start>true</auto_start>
        <trajectory id="0" type="walk" tension="1.0">
{wp}        </trajectory>
      </script>
    </actor>
''')


# ================================================================ THE FLOOR
R3 = math.sqrt(3) / 2
K = 1 / math.sqrt(3)
P2 = (L, 0.0)
P3 = (L / 2, -L * R3)

A = Frame(0, 0, 0)               # courtyard side 1   0:22 - 1:02
B = Frame(*P2, -120)             # courtyard side 2   1:51 - 2:14
C = Frame(*P3, 120)              # courtyard side 3   2:21 - 2:38
Z = Frame(-20, 0, 0)             # link corridor      0:05 - 0:18
E = Frame(-20 - W * R3, -W / 2, -60)  # second wing   3:18 - 4:43
# (E keeps the same convention: right edge d=0, left edge d=W)


def build():
    # ---- courtyard (triangle) ------------------------------------------------
    begin()
    for f in (A, B, C):
        courtyard_side(f, 0, L, 0)
    end('courtyard_parapet')

    # ---- corridor A -----------------------------------------------------------
    lift_lobby(A, 0.5, 7, +1, 7.5, 1)
    room(A, 7, 14, +1, 7.5, [9], 'ADVANCED NETWORKS LAB', 'ADVANCED\nNETWORKS\nLAB')
    room(A, 14, 20, +1, 7.5, [15.5], 'LAB 2')
    room(A, 20, 28.5, +1, 7.5, [22, 26.5], 'CLASSROOM 1')
    begin()                                       # staircase recess, 1:07
    for a, b in (((28.5, W), (28.5, 9)), ((33, W), (33, 9)), ((28.5, 9), (33, 9))):
        seg(A, a, b)
    stairs(A, 28.9, 32.6, 6.4, +1)
    door_sign(A, 30.75, 9, 'STAIRS', -90, z=2.7)
    end('staircase_a')

    # ---- corner lobby at P2 -----------------------------------------------------
    begin()
    wall_with_doors(G, (33, W), (45, W), [3], +1)
    seg(G, (33, W), (33, 10.5)); seg(G, (45, W), (45, 10.5)); seg(G, (33, 10.5), (45, 10.5))
    door_sign(G, 36, W, 'DIGITAL SYSTEM DESIGN LAB', -90)
    floor_label(39, 6.8, 'DIGITAL SYSTEM\nDESIGN LAB', 0.75)
    end('digital_system_design_lab')
    begin()
    wall_with_doors(G, (34, -6), (45, -6), [5], -1)
    seg(G, (37.5, -6), (37.5, -12)); seg(G, (45, -6), (45, -12)); seg(G, (37.5, -12), (45, -12))
    door_sign(G, 39, -6, 'LAB 4', 90)
    floor_label(41.5, -9, 'LAB 4', 0.9)
    end('lab_4')
    begin()                                       # lift core on the far wall, 1:19
    seg(G, (45, -6), (45, W))
    G.box(44.85, -1.5, 0, 0.12, 6.0, H, MARBLE)
    for i, y in enumerate((-2.7, -0.3)):
        G.box(44.77, y, 0, 0.06, 1.25, 2.25, DARK)
        G.box(44.73, y, 0.05, 0.03, 0.95, 2.05, STEEL, False)
        door_sign(G, 44.84, y, f'LIFT {i + 1}', 180, z=2.6)
    floor_label(41.5, -1.5, 'LIFTS', 0.8)
    end('lift_lobby_2')

    # ---- corridor B -----------------------------------------------------------
    begin()
    seg(B, (6 / R3 - W * K, W), (6.2, W))
    for a, b in (((6.2, W), (6.2, 6.2)), ((10, W), (10, 6.2)), ((6.2, 6.2), (10, 6.2))):
        seg(B, a, b)
    stairs(B, 6.6, 9.6, 3.7, +1)
    door_sign(B, 8.1, 6.2, 'STAIRS', -90, z=2.7)
    end('staircase_b')
    room(B, 10, 16.5, +1, 7, [12], 'CLASSROOM 2')
    room(B, 16.5, 23, +1, 7, [18.5], 'CLASSROOM 413')
    room(B, 23, 30, +1, 7, [25], 'CLASSROOM 3')

    # ---- corner at P3 ---------------------------------------------------------
    px, py = P3
    yb = py - 3.5
    begin()
    seg(B, (30, W), (L + (3.5 / R3) - W * K, W))
    seg(C, (-(3.5 / R3) + W * K, W), (2, W))
    wall_with_doors(G, (px - 4, yb), (px + 4, yb), [4], -1)
    seg(G, (px - 4, yb), (px - 4, yb - 6)); seg(G, (px + 4, yb), (px + 4, yb - 6))
    seg(G, (px - 4, yb - 6), (px + 4, yb - 6))
    door_sign(G, px, yb, 'LAB 5', 90)
    floor_label(px, yb - 3.2, 'LAB 5', 0.9)
    end('lab_5')

    # ---- corridor C -----------------------------------------------------------
    room(C, 2, 9.5, +1, 7, [4, 7.5], 'CLASSROOM 4')
    room(C, 9.5, 17, +1, 7, [11.5, 15], 'CLASSROOM 5')
    room(C, 17, 24, +1, 7, [19, 22], 'CLASSROOM 6')
    begin()
    seg(C, (24, W), (L + W * K, W))
    end('corridor_c_end_wall')

    # ---- link corridor + terrace ----------------------------------------------
    begin()
    courtyard_side(Z, 0, 15.5, W)
    seg(Z, (15.5, W), (20.5, W))
    pillars_open(Z, 0, 20 - 2 * W * K, 0)
    end('link_corridor')
    begin()
    pillars_open(E, 1.5, 14, W)
    glass_partition(E, 14, 22, W)                 # glazed screen, 3:27 - 3:36
    seg(E, (14, W), (14, 20 * R3), 0, 1.1)       # terrace parapet, open to outside
    glass_partition(Z, 12.6, 16.5, 0)             # test pane across one terrace opening
    x, y = E.pt(7, 9)
    floor_label(x, y, 'TERRACE', 1.0)
    end('terrace')

    # ---- rest room hall at the west end -----------------------------------------
    begin()
    wall_with_doors(G, (-30, 5), (-20, 5), [6], +1)
    seg(G, (-20, W), (-20, 5))
    seg(G, (-28, 5), (-28, 11)); seg(G, (-20, 5), (-20, 11)); seg(G, (-28, 11), (-20, 11))
    seg(G, (-24, 7.5), (-24, 11), color=SKIRT)
    door_sign(G, -24, 5, 'GENTS REST ROOM', -90, color=BLUE)
    floor_label(-22, 9, 'REST\nROOM', 0.8)
    floor_label(L / 2, -9, 'COURTYARD', 1.4)
    end('rest_room')
    begin()
    seg(G, (-30, -4), (-30, 5), 0, 1.0); seg(G, (-30, -4), (-30, 5), 2.4, H)
    seg(G, (-30, -4), (-30, -1.5)); seg(G, (-30, 3.5), (-30, 5))
    ex, ey = E.pt((4 - W / 2) / R3, 0)
    seg(G, (-30, -4), (ex, -4))
    G.box(-27, -3.88, 0, 1.6, 0.08, 2.2, STEEL)     # grey fire door (closed)
    G.box(-29.5, 4.2, 0, 0.5, 1.4, 1.3, STEEL)      # drinking water unit
    bin_(G, -22.6, 4.6)
    end('rest_room_hall')

    # ---- second wing, first half (right side) -------------------------------------
    begin()
    seg(E, ((4 - W / 2) / R3, 0), (4, 0))
    end('wing_wall_start')
    lift_lobby(E, 4, 10.5, -1, 7.5, 3, lifts_at_start=False)
    room(E, 10.5, 17.5, -1, 7.5, [12.5], 'CLASSROOM 7')
    room(E, 17.5, 24.5, -1, 7.5, [19.5], 'CLASSROOM 8')
    room(E, 24.5, 31, -1, 7.5, [26, 29.5], 'CLASSROOM 9')
    begin()                                        # open hall on the left, 3:39
    pillars_open(E, 22, 31, W, 4.5)
    seg(E, (22, W), (22, 9.8)); seg(E, (31, W), (31, 9.8))
    seg(E, (22, 9.8), (31, 9.8), 0, 1.1)
    x, y = E.pt(26.5, 6.4)
    floor_label(x, y, 'OPEN HALL', 0.8)
    end('open_hall')

    # ---- second wing, second half ---------------------------------------------------
    room(E, 31, 38, +1, 6.8, [33], 'CLASSROOM 10')
    room(E, 38, 45, +1, 6.8, [40], 'CLASSROOM 11')
    begin()                                        # dark recess, 4:12
    for a, b in (((45, W), (45, 5.5)), ((48, W), (48, 5.5)), ((45, 5.5), (48, 5.5))):
        seg(E, a, b, color=MARBLE)
    end('recess')
    room(E, 48, 55, +1, 6.8, [51], 'FACULTY CABIN 1', 'FACULTY\nCABIN 1')
    room(E, 55, 62, +1, 6.8, [58], 'FACULTY CABIN 2', 'FACULTY\nCABIN 2')
    begin()                                        # small window bay, 3:57
    seg(E, (31, 0), (33, 0)); seg(E, (33, 0), (33, -5)); seg(E, (37.5, 0), (37.5, -5))
    seg(E, (33, -5), (37.5, -5), 0, 1.0); seg(E, (33, -5), (37.5, -5), 2.4, H)
    end('window_bay')
    lift_lobby(E, 37.5, 44, -1, 7.5, 4, lifts_at_start=False)
    room(E, 44, 51, -1, 7.5, [46], 'CLASSROOM 12')
    room(E, 51, 58, -1, 7.5, [53], 'CLASSROOM 13')
    lift_lobby(E, 58, 64.5, -1, 7.5, 5, lifts_at_start=False)
    begin()
    seg(E, (62, W), (64.5, W)); seg(E, (64.5, W), (64.5, 0))
    end('wing_end_wall')

    # ---- a few props -----------------------------------------------------------------
    begin()
    A.box(12, W - 0.25, 0, 2.4, 0.4, 1.9, LOCKER)
    A.box(18, W - 0.25, 0, 2.4, 0.4, 1.9, LOCKER)
    G.box(42.5, W - 0.25, 0, 3.0, 0.4, 1.9, LOCKER)
    board(A, 7.6, +1); board(A, 10.7, +1, (0.2, 0.22, 0.22))
    board(G, 38.4, +1); board(B, 17.2, +1, SKIRT)
    hose(Z, 19.4, +1); hose(B, 5.7, +1); hose(E, 11, -1); hose(E, 32, -1)
    extinguisher(A, 21, +1); extinguisher(B, 20.5, +1); extinguisher(E, 14.2, -1); extinguisher(E, 56, +1)
    bin_(A, 2.2, 0.5); bin_(B, 6.6, 0.5, RED); bin_(B, 29, W - 0.35); bin_(E, 44.6, W - 0.35, DARK)
    G.box(38.0, -5.6, 0, 0.6, 0.5, 0.8, STEEL)       # water stand by the notice board
    bench(E, 3.6, W + 2.0); bench(E, 8, W + 2.0)      # terrace benches, 2:50
    bench(E, 26.5, W + 5.8)
    end('props')

    # ---- CCTV ------------------------------------------------------------------------
    # cctv(frame, s, d, yaw, near, far): the camera sees the floor from `near` to
    # `far` metres in front of it. Pitch and field of view are worked out from that,
    # and each camera starts where the previous one stops, so views do not overlap.
    cctv(G, -29.7, 4.7, -52, 2.0, 10.8, hfov=62)       # 1  rest room hall
    cctv(G, -22.0, W / 2, 0, 2.0, 20.0)                # 2  link corridor
    cctv(G, -4.0, W / 2, 0, 2.0, 20.0)                 # 3  corridor A, first half
    cctv(G, 14.0, W / 2, 0, 2.0, 20.0)                 # 4  corridor A, second half
    cctv(G, 33.4, W - 0.3, -38, 2.0, 13.0, hfov=84)    # 5  corner lobby (lifts, two labs)
    cctv(B, 1.5, W / 2, 0, 2.0, 19.5)                  # 6  corridor B, first half
    cctv(B, 19.0, W / 2, 0, 2.0, 19.5)                 # 7  corridor B, second half + blind corner
    cctv(C, -1.5, W / 2, 0, 2.0, 19.0)                 # 8  corridor C, first half
    cctv(C, 15.5, W / 2, 0, 2.0, 18.0)                 # 9  corridor C, second half
    cctv(E, 0.5, W / 2, 0, 2.0, 18.0)                  # 10 second wing, terrace side
    cctv(E, 16.5, W / 2, 0, 2.0, 18.0)                 # 11 second wing, open hall
    cctv(E, 32.5, W / 2, 0, 2.0, 18.0)                 # 12 second wing, lifts
    cctv(E, 48.5, W / 2, 0, 2.0, 15.8)                 # 13 second wing, faculty cabins

    # ---- people: (frame, s, d) points, walked in a closed loop --------------------------
    walker(1, [(A, 1, 1.15), (A, 34, 1.15), (G, 37, -2), (B, 3, 1.0), (B, 33, 1.0),
               (C, 1.5, 1.0), (C, 33, 1.0)], 1.1)                  # laps the courtyard
    walker(2, [(Z, 4, 2.0), (A, 29, 2.0), (A, 29, 1.4), (Z, 4, 1.4)], 1.0)  # link <-> corridor A
    walker(3, [(E, 3, .8), (E, 60, .8), (E, 60, 1.9), (E, 3, 1.9)], 1.2)    # length of second wing
    walker(4, [(G, 43, 1.2), (G, 36.5, 1.2), (G, 39, -4.6), (G, 43, -4.2)], 0.8)  # crowd at the lifts


HEADER = '''<?xml version="1.0" ?>
<!-- GENERATED by scripts/generate_world.py - edit that file, not this one.
     Gazebo Harmonic (gz sim 8) + ROS 2. Keep labels/ (sign images) and meshes/ (walking person) next to this file. -->
<sdf version="1.9">
  <world name="world_university">
    <physics name="4ms" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>

    <scene>
      <ambient>0.65 0.65 0.65 1</ambient>
      <background>0.75 0.85 0.95 1</background>
      <shadows>false</shadows>
      <grid>false</grid>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 30 0 0 0</pose>
      <diffuse>0.75 0.75 0.72 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>-0.4 0.3 -0.85</direction>
    </light>
    <light type="directional" name="fill">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 30 0 0 0</pose>
      <diffuse>0.35 0.35 0.38 1</diffuse>
      <specular>0 0 0 1</specular>
      <direction>0.5 -0.4 -0.6</direction>
    </light>

    <model name="floor">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material><ambient>0.72 0.67 0.60 1</ambient><diffuse>0.72 0.67 0.60 1</diffuse><specular>0.1 0.1 0.1 1</specular></material></visual>
      </link>
    </model>

'''

BRIDGE = [('/clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock', 'GZ_TO_ROS'),
          ('/cmd_vel', 'geometry_msgs/msg/Twist', 'gz.msgs.Twist', 'ROS_TO_GZ'),
          ('/odom', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry', 'GZ_TO_ROS'),
          ('/robot/front_cam/image', 'sensor_msgs/msg/Image', 'gz.msgs.Image', 'GZ_TO_ROS')]


def write_bridge(path):
    rows = list(BRIDGE)
    for c in cameras:
        t = f"/cctv/cam_{c['n']}/"
        rows.append((t + 'image', 'sensor_msgs/msg/Image', 'gz.msgs.Image', 'GZ_TO_ROS'))
        rows.append((t + 'camera_info', 'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo', 'GZ_TO_ROS'))
    with open(path, 'w') as fh:
        for t, r, g, way in rows:
            fh.write(f'- ros_topic_name: "{t}"\n  gz_topic_name: "{t}"\n  ros_type_name: "{r}"\n'
                     f'  gz_type_name: "{g}"\n  direction: {way}\n')
            if 'cctv' in t:
                fh.write('  lazy: true\n')


if __name__ == '__main__':
    build()
    write_bridge(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'bridge.yaml'))
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds', 'world_university.sdf')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w') as fh:
        fh.write(HEADER + ''.join(models) + '  </world>\n</sdf>\n')
    for c in cameras:
        print(f"cam_{c['n']:<2} {c['x']:8.2f} {c['y']:8.2f} {c['z']:.2f}  0.0 {c['pitch']:.3f} {c['yaw']:7.3f}"
              f"   pitch {math.degrees(c['pitch']):.0f} deg, {c['w']}x{c['h']}")
    print(f'{os.path.normpath(out)}: {len(models)} models, {os.path.getsize(out) / 1024:.0f} KB')
