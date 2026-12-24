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
W = 4.0          # corridor width: three people and the robot side by side
DOOR = 1.4       # door width (doors are closed: rooms are not modelled)
DOOR_H = 2.2
SILL = 0.95      # half-wall height on the courtyard side

CAM_Z = 2.85     # CCTV height, just under the 3.0 m ceiling
MARKER_Z = 0.2   # height of the robot's top marker; coverage is worked out here
CAM_PX = 800     # CCTV image width in pixels
CAM_HZ = 10      # CCTV frame rate
GLASS_FLAG = 2   # visibility flag carried only by glass panes

WALL = (0.90, 0.85, 0.74)
SKIRT = (0.93, 0.91, 0.86)
WOOD = (0.62, 0.29, 0.10)
MARBLE = (0.52, 0.47, 0.41)
ORANGE = (0.95, 0.38, 0.05)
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

    def cyl(self, s, d, z, rad, h, color, collide=True):
        """Upright cylinder centred at (s, d), standing on height z."""
        x, y = self.pt(s, d)
        boxes.append((x, y, z, z + h, 2 * rad, 2 * rad, self.a))
        emit(f'<cylinder><radius>{rad:.3f}</radius><length>{h:.3f}</length></cylinder>',
             (x, y, z + h / 2, 0, 0, 0), color, collide)

    def ball(self, s, d, z, rad, color):
        x, y = self.pt(s, d)
        emit(f'<sphere><radius>{rad:.3f}</radius></sphere>', (x, y, z, 0, 0, 0), color, False)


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


def plant(f, s, d):
    f.cyl(s, d, 0, 0.19, 0.36, (0.55, 0.27, 0.15))
    f.cyl(s, d, 0.36, 0.03, 0.4, (0.30, 0.20, 0.10), False)
    for ds, dd, z, k in ((0, 0, 1.0, 0.27), (0.12, 0.08, 0.82, 0.18), (-0.12, -0.07, 0.85, 0.19)):
        f.ball(s + ds, d + dd, z, k, (0.12, 0.42, 0.16))


def chair(f, s, d, back, color=(0.15, 0.30, 0.55)):
    """back = +1 if the backrest is on the higher-d side, -1 for the lower-d side."""
    f.box(s, d, 0.42, 0.44, 0.42, 0.05, color)
    f.box(s, d + back * 0.20, 0.47, 0.44, 0.04, 0.42, color)
    for ds in (-0.19, 0.19):
        for dd in (-0.18, 0.18):
            f.box(s + ds, d + dd, 0, 0.035, 0.035, 0.42, DARK)


def table(f, s, d, ls=1.2, ld=0.55):
    f.box(s, d, 0.70, ls, ld, 0.05, WOOD)
    for ds in (-1, 1):
        for dd in (-1, 1):
            f.box(s + ds * (ls / 2 - 0.05), d + dd * (ld / 2 - 0.05), 0, 0.05, 0.05, 0.70, DARK)


def cone(f, s, d):
    f.box(s, d, 0, 0.32, 0.32, 0.03, (0.05, 0.05, 0.05))
    for k, (rad, c) in enumerate(((0.12, ORANGE), (0.09, (0.95, 0.95, 0.95)), (0.06, ORANGE), (0.035, ORANGE))):
        f.cyl(s, d, 0.03 + 0.14 * k, rad, 0.14, c)


def carton(f, s, d, z=0.0, a=0.45, h=0.35):
    f.box(s, d, z, a, a, h, (0.70, 0.52, 0.32))
    f.box(s, d, z + h, a, 0.06, 0.004, (0.85, 0.75, 0.55), False)


def trolley(f, s, d):
    f.box(s, d, 0.16, 0.90, 0.50, 0.06, STEEL)
    f.box(s - 0.43, d, 0.22, 0.04, 0.50, 0.75, STEEL)
    for ds in (-0.35, 0.35):
        for dd in (-0.19, 0.19):
            f.cyl(s + ds, d + dd, 0, 0.05, 0.16, DARK)
    carton(f, s + 0.12, d, 0.22, 0.45, 0.35)


def wet_floor(f, s, d):
    f.box(s, d, 0, 0.06, 0.32, 0.62, (0.95, 0.80, 0.05))


cameras = []


def cctv(f, s, d, yaw, near, far, hfov=64):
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
# Shape: AB4's outline on the map, matched to the turns in the video.
#   rest room hall -> link -> A -> west lobby -> B -> C (slanted) -> link -> second wing
LINK = 24.0      # rest room hall to the ring                         0:05 - 0:18
LA = 36.0        # corridor A, the long side                          0:22 - 1:02
DEPTH = 15.0     # courtyard size between corridors A and B
SLANT = 44.0     # angle between corridors A and C, degrees
LE = 73.0        # length of the second wing

_t = math.tan(math.radians(SLANT))
LB = LA - DEPTH / _t                          # corridor B            1:51 - 2:14
LC = DEPTH / math.sin(math.radians(SLANT))    # corridor C            2:21 - 2:38
K = W / _t                                    # how far C's outer wall runs on into the link
BEND = W * math.tan(math.radians(SLANT / 2))  # extra outer wall at the B-C bend

A = Frame(0, 0, 0)
D = Frame(LA, 0, -90)                         # west side of the ring, along the courtyard
B = Frame(LA, -DEPTH, 180)
C = Frame(LA - LB, -DEPTH, 180 - SLANT)
Z = Frame(-LINK, 0, 0)
WING = -100.0                                 # heading of the second wing
_w = math.radians(WING)
E = Frame(-LINK + W * math.sin(_w), -W * math.cos(_w), WING)   # 3:18 - 4:43
LOBBY = 14.0                                  # west lobby, x from LA to LA + LOBBY


def door(f, s, d, face, name, floor=None, color=SIGN):
    """Closed double door on a wall, its name board, and a floor label behind it."""
    x, y = f.pt(s, d)
    g = Frame(x, y, math.degrees(f.a) + face)
    g.box(0.09, 0, 0, 0.06, DOOR + 0.16, DOOR_H + 0.08, (0.40, 0.18, 0.06))
    for k in (-1, 1):
        g.box(0.125, k * DOOR / 4, 0.02, 0.05, DOOR / 2 - 0.02, DOOR_H - 0.02, WOOD)
        g.box(0.153, k * 0.24, 1.15, 0.01, 0.12, 0.65, (0.75, 0.82, 0.85), False)
        g.box(0.17, k * 0.07, 0.95, 0.04, 0.03, 0.25, STEEL, False)
    door_sign(g, 0.02, 0, name, 0, z=2.55, color=color)
    text, size = floor or name.replace(' ', '\n', 1), 0.62
    half_w = (text_width(text, 0.9 * size) + 0.4) / 2
    half_h = size * 1.45 * (text.count('\n') + 1) / 2
    lx, ly = g.pt(-0.5 - half_w * abs(math.cos(g.a)) - half_h * abs(math.sin(g.a)), 0)
    floor_label(lx, ly, text, size)


def lift_bank(x, y, face, width, lifts):
    """Marble wall with lifts. (x, y) = middle of the wall, face = heading it looks towards.
    lifts = [(offset, name, is_open)]. Each lift has a real 1.7 m cabin behind the wall."""
    g = Frame(x, y, face)
    gap = 1.2                                   # clear door width
    edges = [-width / 2]
    for c, _, _ in sorted(lifts):
        edges += [c - gap / 2, c + gap / 2]
    edges.append(width / 2)
    for a, b in zip(edges[::2], edges[1::2]):
        g.box(0, (a + b) / 2, 0, 0.2, b - a, H, MARBLE)
    for c, name, is_open in lifts:
        g.box(0, c, 2.2, 0.2, gap, H - 2.2, MARBLE)
        for k in (-1, 1):
            g.box(0.11, c + k * (gap / 2 + 0.06), 0, 0.05, 0.12, 2.32, DARK)
            if is_open:
                g.box(-0.05, c + k * (gap / 2 - 0.04), 0, 0.04, 0.08, 2.2, STEEL)
            else:
                g.box(-0.05, c + k * gap / 4, 0, 0.04, gap / 2 - 0.01, 2.2, STEEL)
            g.box(-0.95, c + k * 0.88, 0, 1.7, 0.06, 2.4, STEEL)
        g.box(0.11, c, 2.2, 0.05, gap, 0.12, DARK)
        g.box(-1.8, c, 0, 0.06, 1.82, 2.4, STEEL)
        g.box(-1.74, c, 0.85, 0.04, 1.5, 0.05, DARK, False)              # handrail
        door_sign(g, 0.03, c, name, 0, z=2.62)
        g.box(0.12, c - gap / 2 - 0.3, 1.0, 0.03, 0.12, 0.3, (0.85, 0.85, 0.87), False)
        g.box(0.14, c - gap / 2 - 0.3, 1.12, 0.02, 0.05, 0.05, (0.1, 0.9, 0.2), False, 0.9)


def lift_lobby(f, s0, s1, side, depth, n, first, near=True):
    """Open recess off a corridor (side +1 = left, -1 = right) with two lifts, the first one open.
    near=True puts them on the wall you pass first (s0), False on the wall you reach last (s1)."""
    e = W if side > 0 else 0.0
    b = e + side * depth
    begin()
    seg(f, (s1 if near else s0, e), (s1 if near else s0, b))      # the wall facing the lifts
    seg(f, (s0, b), (s1, b))
    x, y = f.pt(s0 if near else s1, (e + b) / 2)
    lift_bank(x, y, math.degrees(f.a) + (0 if near else 180), depth,
              [(-1.35, f'LIFT {first}', True), (1.35, f'LIFT {first + 1}', False)])
    door_sign(f, (s0 + s1) / 2, b, 'STAIRS', -90 * side, z=2.3)
    x, y = f.pt((s0 + s1) / 2 + (0.8 if near else -0.8), (e + b) / 2)
    floor_label(x, y, 'LIFTS', 0.8)
    end(f'lift_lobby_{n}')


def build():
    # ---- courtyard: half walls and pillars on all four sides ---------------------
    begin()
    courtyard_side(A, 0, LA, 0)
    courtyard_side(D, 0, DEPTH, 0)
    courtyard_side(B, 0, LB, 0)
    courtyard_side(C, 0, LC, 0)
    floor_label(LA * 0.62, -DEPTH / 2, 'COURTYARD', 1.4)
    end('courtyard')

    # ---- corridor A ------------------------------------------------------------------
    lift_lobby(A, 0.5, 7.5, +1, 6, 1, 1)
    begin()
    seg(A, (7.5, W), (LA + LOBBY, W))
    seg(A, (0, W), (0.5, W))
    door(A, 10.5, W, -90, 'ADVANCED NETWORKS LAB', 'ADVANCED\nNETWORKS\nLAB')
    door(A, 17.5, W, -90, 'LAB 2')
    door(A, 24, W, -90, 'CLASSROOM 1')
    door_sign(A, 32, W, 'STAIRS', -90, z=2.3)
    door(A, LA + 3, W, -90, 'DIGITAL SYSTEM DESIGN LAB', 'DIGITAL SYSTEM\nDESIGN LAB')
    end('corridor_a')

    # ---- west lobby: lift block in the middle, 1:14 - 1:50 --------------------------------
    xw, ys = LA + LOBBY, -DEPTH - W
    begin()
    seg(G, (xw, W), (xw, ys)); seg(G, (xw, ys), (LA, ys))
    door(G, xw, 0.5, 180, 'LAB 3')
    door(G, xw, -13.6, 180, 'LAB 6')                                # beside the back lifts, 1:45
    door(G, LA + 5, ys, 90, 'LAB 4')
    cx0, cy0, cy1 = LA + 7.4, -4.5, -10.5       # the block: two lifts on the front, two on the back
    lift_bank((cx0 + xw) / 2, cy0, 90, xw - cx0, [(1.5, 'LIFT 3', True), (-1.5, 'LIFT 4', False)])
    seg(G, (cx0, cy0), (cx0, cy1), color=MARBLE, t=0.2)
    lift_bank((cx0 + xw) / 2, cy1, -90, xw - cx0, [(-1.5, 'LIFT 5', True), (1.5, 'LIFT 6', False)])   # 1:42
    floor_label((cx0 + xw) / 2, -2.2, 'LIFTS', 0.8)
    floor_label((cx0 + xw) / 2, -12.4, 'LIFTS', 0.8)
    for y in (-11.1, -12.0):
        G.box(xw - 0.12, y, 1.1, 0.04, 0.7, 1.0, BLUE, False)
    for y in (-6.0, -7.4):
        G.box(cx0 - 0.12, y, 0.9, 0.04, 0.9, 1.3, (0.92, 0.94, 0.95), False)
    G.box(cx0 - 0.14, -9.3, 0.7, 0.1, 0.8, 1.2, RED, False)
    G.box(xw - 0.3, -16.9, 0, 0.4, 3.6, 1.9, LOCKER)
    G.box(xw - 3.6, ys + 0.3, 0, 4.0, 0.4, 1.9, LOCKER)
    G.box(xw - 3.6, W - 0.3, 0, 3.0, 0.4, 1.9, LOCKER)
    end('west_lift_lobby')

    # ---- corridor B --------------------------------------------------------------------
    begin()
    seg(B, (0, W), (LB + BEND, W))
    door_sign(B, 3, W, 'STAIRS', -90, z=2.3)
    door(B, 7, W, -90, 'CLASSROOM 2')
    door(B, 12, W, -90, 'CLASSROOM 413')
    door(B, 16.5, W, -90, 'CLASSROOM 3')
    door(B, 20.4, W, -90, 'LAB 5')
    end('corridor_b')

    # ---- corridor C, the slanted side ------------------------------------------------------
    begin()
    seg(C, (-BEND, W), (LC + K, W))
    door(C, 3.5, W, -90, 'CLASSROOM 4')
    door(C, 8.5, W, -90, 'CLASSROOM 5')
    door(C, 13.5, W, -90, 'CLASSROOM 6')
    end('corridor_c')

    # ---- link corridor + terrace --------------------------------------------------------------
    begin()
    courtyard_side(Z, 0, LINK - 6, W)
    seg(Z, (LINK - 6, W), (LINK, W))
    pillars_open(Z, 0, LINK - W / math.sin(math.radians(SLANT)), 0)
    glass_partition(Z, 9.1, 13.65, 0)             # test pane across one terrace opening
    end('link_corridor')
    begin()
    pillars_open(E, 0.3, 16, W)
    glass_partition(E, 16, 24, W)                 # glazed screen, 3:27 - 3:36
    n1, n2 = C.pt(16, W + 7), C.pt(16, W)
    seg(G, E.pt(16, W), n1, 0, 1.1)
    seg(G, n1, n2)
    floor_label(-14, -7, 'TERRACE', 1.2)
    end('terrace')

    # ---- rest room hall --------------------------------------------------------------------------
    x0, x1, y0, y1 = -LINK - 10, -LINK, -3.0, 6.5
    begin()
    seg(G, (x0, y0), (x0, y1), 0, 1.0); seg(G, (x0, y0), (x0, y1), 2.4, H)
    seg(G, (x0, y0), (x0, -0.5)); seg(G, (x0, 4), (x0, y1))
    sx = (E.y - y0) / -math.sin(_w)
    seg(G, (x0, y0), E.pt(sx, 0))
    G.box(-LINK - 7.6, y0 + 0.1, 0, 0.08, 0.08, 2.2, STEEL)
    G.box(-LINK - 7.6, y0 + 0.12, 0, 1.6, 0.08, 2.2, STEEL)          # grey fire door (closed)
    G.box(x0 + 0.5, 5.4, 0, 0.5, 1.4, 1.3, STEEL)                      # drinking water unit
    seg(G, (x1, W), (x1, y1))
    rx = -LINK - 4                                                  # rest room entrance, 0:01
    seg(G, (x0, y1), (rx - 1.2, y1)); seg(G, (rx + 1.2, y1), (x1, y1))
    seg(G, (rx - 1.2, y1), (rx + 1.2, y1), 2.3, H)
    seg(G, (rx - 1.2, y1), (rx - 1.2, y1 + 2)); seg(G, (rx + 1.2, y1), (rx + 1.2, y1 + 2))
    seg(G, (rx - 1.2, y1 + 2), (rx + 1.2, y1 + 2))
    G.box(rx, y1 + 1.88, 0.1, 0.8, 0.06, 1.9, STEEL)
    for k in (-1, 1):
        G.box(rx + k * 1.08, y1 + 1.0, 0, 0.06, 0.9, 2.1, WOOD)
    door_sign(G, rx, y1, 'GENTS REST ROOM', -90, z=2.6, color=BLUE)
    floor_label(rx, y1 + 3.6, 'REST ROOM', 0.8)
    bin_(G, rx + 1.8, y1 - 0.45)
    end('rest_room_hall')

    # ---- second wing, right side ------------------------------------------------------------------
    begin()
    for a, b in ((sx, 6), (13, 35), (39, 42), (49, 66)):
        seg(E, (a, 0), (b, 0))
    for s, name in ((16, 'CLASSROOM 7'), (22, 'CLASSROOM 8'), (28, 'CLASSROOM 9'),
                    (53, 'CLASSROOM 12'), (60, 'CLASSROOM 13')):
        door(E, s, 0, 90, name)
    seg(E, (35, 0), (35, -4)); seg(E, (39, 0), (39, -4))             # small window bay, 3:57
    seg(E, (35, -4), (39, -4), 0, 1.0); seg(E, (35, -4), (39, -4), 2.4, H)
    end('wing_right')
    lift_lobby(E, 6, 13, -1, 6, 3, 7, near=False)                   # 3:20, two lifts on the far wall
    lift_lobby(E, 42, 49, -1, 6, 4, 9)                              # 4:06, two lifts on the near wall
    begin()                                                         # end of the wing, 4:31 - 4:36
    seg(E, (66, 0), (66, -6)); seg(E, (69.6, -6), (LE, -6))         # plain wall; back wall where the stairs are
    x, y = E.pt(67.8, -6)
    lift_bank(x, y, WING + 90, 3.6, [(0.5, 'LIFT 11', True)])       # one lift on the back wall, beside the stairs
    door_sign(E, 71.3, -6, 'STAIRS', 90, z=2.3)
    x, y = E.pt(69.0, -3.2)
    floor_label(x, y, 'LIFT', 0.8)
    for a, b, win in ((W, 1.9, False), (1.9, 0.4, True), (0.4, -1.6, False), (-1.6, -5.2, True), (-5.2, -6, False)):
        if win:
            seg(E, (LE, a), (LE, b), 0, 1.0); seg(E, (LE, a), (LE, b), 2.4, H)
            for k in range(4):
                E.box(LE, a + (b - a) * k / 3, 1.0, 0.06, 0.06, 1.4, DARK, False)
        else:
            seg(E, (LE, a), (LE, b))
    E.box(LE - 0.7, -0.6, 0, 1.4, 1.2, H, WALL)                     # wall stub with the hose box
    E.box(LE - 0.7, 0.06, 0.7, 0.8, 0.12, 1.2, RED, False)
    end('wing_end')

    # ---- second wing, left side -------------------------------------------------------------------
    begin()
    pillars_open(E, 24, 34, W, 5)                                   # open hall, 3:39
    seg(E, (24, W), (24, W + 7)); seg(E, (34, W), (34, W + 7))
    seg(E, (24, W + 7), (34, W + 7), 0, 1.1)
    x, y = E.pt(29, W + 3.5)
    floor_label(x, y, 'OPEN HALL', 0.9)
    seg(E, (34, W), (47, W)); seg(E, (48.8, W), (LE, W))
    seg(E, (47, W), (48.8, W), 2.3, H)                              # washroom entrance, 4:11
    seg(E, (47, W), (47, W + 2)); seg(E, (48.8, W), (48.8, W + 2)); seg(E, (47, W + 2), (48.8, W + 2))
    for ds in (47.12, 48.68):
        E.box(ds, W + 1.0, 0, 0.04, 1.8, 1.3, (0.62, 0.62, 0.58), False)     # wall tiles
    E.box(47.9, W + 0.95, 0.0, 1.6, 1.7, 0.012, (0.05, 0.05, 0.06), False)    # black floor
    E.box(47.9, W + 1.88, 0.1, 0.8, 0.06, 1.9, STEEL)
    door_sign(E, 47.9, W, 'WASHROOM', -90, z=2.6, color=BLUE)
    x, y = E.pt(47.9, W + 5.0)
    floor_label(x, y, 'WASHROOM', 0.8)
    door(E, 37.5, W, -90, 'CLASSROOM 10')
    door(E, 44, W, -90, 'CLASSROOM 11')
    door(E, 55, W, -90, 'FACULTY CABIN 1', 'FACULTY\nCABIN 1')
    door(E, 62.5, W, -90, 'FACULTY CABIN 2', 'FACULTY\nCABIN 2')
    end('wing_left')

    # ---- things you would bump into or navigate by ---------------------------------------------------
    begin()
    A.box(14, W - 0.27, 0, 2.4, 0.4, 1.9, LOCKER)
    A.box(20.8, W - 0.27, 0, 2.4, 0.4, 1.9, LOCKER)
    board(A, 8.6, +1); board(A, 12.2, +1, (0.2, 0.22, 0.22), 0.9)
    board(A, LA + 6.5, +1); board(B, 9.4, +1, SKIRT)
    hose(Z, LINK - 2, +1); hose(B, 1, +1); hose(E, 14.1, -1); hose(E, 33, -1)
    extinguisher(A, 27, +1); extinguisher(B, 14.2, +1); extinguisher(E, 19, -1); extinguisher(E, 58.8, +1)
    bin_(A, 9, 0.5); bin_(D, DEPTH - 1, 0.5, RED); bin_(B, 18.5, W - 0.4); bin_(E, 50.6, W - 0.4, DARK)
    bench(E, 5, W + 2.0); bench(E, 10, W + 2.0); bench(E, 25.5, W + 5.8)
    end('props')

    # ---- everyday objects. Against the walls, except five things left in the way on purpose ------------
    begin()
    plant(Z, 3, 3.5); plant(A, 26, 3.6); plant(A, 30, 0.45); plant(D, 7.5, 0.45); plant(B, 9.7, 3.6)
    plant(C, 6, 3.6); plant(C, 11, 3.6); plant(E, 31, 0.4); plant(E, 58, 3.6); plant(E, 64.5, 0.4)
    for s in (28.2, 28.8, 29.4):
        chair(A, s, 3.62, +1)
    for s in (24.4, 25.0, 25.6):
        chair(E, s, 0.38, -1)
    for y in (0.6, 1.2, 1.8):
        chair(Frame(x0, 0, 90), y, -0.4, +1)                       # rest room hall
    table(E, 18.1, 0.42)                                           # beside the extinguisher, 3:18
    table(E, 31, W + 5.6, 1.6, 0.8); chair(E, 30.6, W + 4.9, -1); chair(E, 31.4, W + 4.9, -1)
    carton(C, 11.9, 0.55); carton(C, 11.9, 0.55, 0.36, 0.38, 0.30)
    trolley(A, 34.6, 3.4)
    # in the way: the robot has to go around these
    cone(B, 13.6, 2.7); cone(B, 14.8, 2.7)
    carton(C, 9.6, 2.7)
    wet_floor(E, 49.8, 1.9)
    trolley(D, 5.0, 3.6)
    end('objects')

    # ---- CCTV ------------------------------------------------------------------------
    # cctv(frame, s, d, yaw, near, far): the camera sees the floor from `near` to
    # `far` metres in front of it. Pitch and field of view are worked out from that,
    # and each camera starts where the previous one stops, so views barely overlap.
    m = W / 2
    cctv(G, x0 + 0.3, y1 - 0.3, -45, 2.0, 12.0, hfov=70)      # 1  rest room hall
    cctv(Z, -1.0, m, 0, 2.0, 19.0)                            # 2  link corridor (robot spawn)
    cctv(A, -8.0, m, 0, 2.0, 20.0)                            # 3  corner of A and C, corridor A start
    cctv(A, 10.0, m, 0, 2.0, 20.0)                            # 4  corridor A, middle
    cctv(A, 28.0, m, 0, 2.0, 21.0)                            # 5  corridor A end, west lobby lifts
    cctv(D, -3.0, 3.6, 0, 4.2, 17.0, hfov=62)                 # 6  west lobby, along the courtyard
    cctv(B, -LOBBY + 0.6, 3.4, -14, 2.0, 14.5, hfov=70)                 # 7  west lobby, locker side
    cctv(B, -0.5, m, 0, 2.0, 21.0)                            # 8  corridor B and the bend
    cctv(C, -1.0, m, 0, 2.0, 20.0)                            # 9  corridor C
    cctv(E, 0.0, m, 0, 2.0, 18.0)                             # 10 second wing, terrace
    cctv(E, 16.0, m, 0, 2.0, 19.0)                            # 11 second wing, glass and open hall
    cctv(E, 33.0, m, 0, 2.0, 20.0)                            # 12 second wing, middle
    cctv(E, 51.0, m, 0, 2.0, 21.5)                            # 13 second wing, faculty cabins
    cctv(A, 7.2, W + 5.7, -135, 1.6, 6.2, hfov=80)            # 14 lifts 1-2
    cctv(E, 6.3, -5.7, 45, 1.6, 6.2, hfov=80)                 # 15 lifts 7-8
    cctv(E, 48.7, -5.7, 135, 1.6, 6.2, hfov=80)               # 16 lifts 9-10
    cctv(E, 71.2, -0.4, -125, 1.6, 6.8, hfov=80)              # 17 lift 11, end of the wing
    cctv(G, LA + 7.6, -15.4, 52, 1.6, 6.6, hfov=80)           # 18 lifts 5-6, back of the west block

    # ---- people: (frame, s, d) points, walked in a closed loop --------------------------
    walker(1, [(A, 1, 1.2), (A, LA + 2, 1.2), (D, DEPTH + 1.2, 2.0), (B, LB, 1.2),
               (C, 1, 1.2), (C, LC - 1, 1.2)], 1.1)                       # laps the courtyard ring
    walker(2, [(Z, 4, 2.9), (A, 30, 2.9), (A, 30, 2.1), (Z, 4, 2.1)], 1.0)  # link <-> corridor A
    walker(3, [(E, 3, 1.1), (E, 64, 1.1), (E, 64, 2.7), (E, 3, 2.7)], 1.2)  # length of the second wing
    walker(4, [(G, LA + 11, 0.2), (G, LA + 4.5, 0.6), (G, LA + 4.5, -13), (G, LA + 10, -13),
               (G, LA + 4.5, -12)], 0.8)                                 # around the west lifts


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
