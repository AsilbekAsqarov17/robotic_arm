"""Tendon-driven robotic hand + forearm. Parametric Blender 4.3 build. 1 unit = 1 mm.

Run:  blender -b -P build_arm.py
Out:  robot_arm.blend, stl/*.stl

Axes: Z up the arm, palm faces -Y, thumb on +X.
Pose: select HAND_CTRL and edit its custom properties (0 = open, 1 = closed).
Five servos, one per finger. The thumb moves as in the first reel: one SG90 turns its base 45 degrees, from a little behind the
palm to a little in front of it, and that same turn winds the line that bends the thumb up and inwards.
"""
import bpy, bmesh, math, os, re
from mathutils import Vector, Matrix

OUT = os.path.dirname(os.path.abspath(__file__))
rad = math.radians

# ------------------------------------------------------------ parameters (mm)
MG = dict(L=40.7, W=19.7, H=37.0, total=42.9, tabL=54.5, tabX=26.6, tabT=2.6, shaft_off=10.2)
SG = dict(L=22.8, W=12.2, H=22.7, total=27.5, tabL=32.2, tabZ=15.9, tabT=2.2, shaft_off=5.9)
PULLEY_R, FLANGE_R = 11.0, 13.5
MOTOR_DEG = 160           # finger servo travel, same as CLOSED_ANGLE in the reel author's firmware
SWING_FROM, SWING_TO = -15, 30  # thumb base, measured in the first reel: degrees in front of the palm's plane, open and closed
SWING_DEG = SWING_TO - SWING_FROM   # also the thumb servo's travel
FD = 14.0                 # finger depth
HY = 3.5                  # hinge offset from finger centre toward the back of the hand
A_PROX, A_DIST = 45, 30   # wedge angles; their sum is each joint's travel
FLEX = rad(A_PROX + A_DIST)
FINGERS = {  # hinge x, z (hand frame), splay deg, width, phalanx lengths
    'pinky':  (-33.0, 80, -20, 14, (31, 22, 20)),
    'ring':   (-13.5, 92,  -9, 16, (37, 26, 23)),
    'middle': (  7.5, 97,  -1, 16, (40, 28, 24)),
    'index':  ( 28.5, 94,   7, 16, (37, 25, 23)),
}
# thumb, measured from the reels with the SG90 as a ruler (about +/-1 mm and +/-5 degrees)
THUMB = (15, (27.5, 22))  # width, phalanx lengths
TH_UP = 17                # open thumb: degrees above straight sideways
TH_R, TH_Z = 36.0, 21.0   # thumb knuckle: distance from the swing axis, height in the hand frame
TH_WEDGE = ((0, 15), (30, 40), (45, 0))   # wedge angles at the near and far end of the base and both phalanges
TH_BENDS = [a[1] + b[0] for a, b in zip(TH_WEDGE, TH_WEDGE[1:])]          # joint travel: 45 and 85 degrees, ended by the wedges
TH_LINE = 4.5             # line's distance from the thumb hinges (fingers: HY + 3)
BASE_H = 52.0
ARM_Z = 58.0              # bottom of forearm
ARM_L = 205.0
HAND_Z = ARM_Z + ARM_L + 1
WALL = 2.8
PROFILE = [(0, 22), (4, 29), (10, 35), (20, 40.5), (32, 43.5), (48, 45), (70, 45.5), (120, 45),
           (150, 44.5), (172, 43), (188, 39), (205, 34.5)]
SEAM = 62.0               # cup / upper shell split
BLOCK_Z = (168.0, 113.0)   # two servo blocks, two servos each
PALM_Y = 13.0
TH_AX = (18.0, -8.0)      # thumb swing axis in hand frame
# palm-to-forearm joint: three tabs on the shell slide up into the wrist collar, one M3 x 8 through each
COLLAR_IN = ((-1, 33.5, 31), (7.5, 32.2, 29.3), (11, 28, 16))   # collar cavity: hand z, x radius, y radius
TAB_T, TAB_GAP, TAB_TOP, FIX_Z = 5.0, .3, 7.0, 4.0               # thickness, fit gap, tab top and screw height (hand z)
WRIST_FIX = (((1, 0), 1.5, 35.3), ((-1, 0), 1.5, 35.3), ((0, 1), 0, 32.8))   # direction, sideways offset, head seat
# cup-to-shell joint: the 4 mm lap is too short for a screw, so three tabs rise from the cup inside the shell (M3 x 8)
CUP_TOP, CUP_FIX_Z = 76.0, 70.0                                    # tab top and screw height (arm z)
CUP_FIX = (((1, 0), 1.5, 45.0), ((-1, 0), 1.5, 45.0), ((0, 1), 0, 43.6))
LID_FIX = [(x, y) for x in (-76, 76) for y in (-44, 44)]           # lid screws, M3 x 10

# ------------------------------------------------------------ scene + materials
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.unit_settings.system = 'METRIC'
scene.unit_settings.scale_length = 0.001
scene.unit_settings.length_unit = 'MILLIMETERS'


def mat(name, col, rough=.5, metal=0., trans=0.):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value = (*col, 1)
    b.inputs['Roughness'].default_value = rough
    b.inputs['Metallic'].default_value = metal
    b.inputs['Transmission Weight'].default_value = trans
    m.diffuse_color = (*col, 1)
    return m


M = dict(
    pla=mat('PLA beige', (.62, .47, .32), .55), pla2=mat('PLA dark', (.035, .035, .04), .5),
    servo=mat('Servo black', (.012, .012, .014), .35), label=mat('Label gold', (.65, .42, .08), .4),
    blue=mat('SG90 blue', (.01, .06, .5), .15, trans=.25), brass=mat('Brass', (.8, .55, .2), .3, 1),
    steel=mat('Steel', (.7, .7, .72), .25, 1), pulley=mat('Pulley green', (.02, .35, .12), .45),
    line=mat('Braided line', (.85, .9, .95), .4), elastic=mat('Elastic cord', (.02, .02, .02), .8),
    orange=mat('Wire orange', (.9, .28, .02), .45), red=mat('Wire red', (.6, .02, .02), .45),
    brown=mat('Wire brown', (.12, .04, .015), .45), yellow=mat('Wire yellow', (.85, .6, .02), .45),
    wblue=mat('Wire blue', (.02, .12, .6), .45), uno=mat('PCB teal', (.0, .18, .24), .4),
    pcb=mat('PCB green', (.01, .16, .05), .4), smoke=mat('Smoked acrylic', (.25, .27, .3), .05, trans=.95),
    white=mat('White plastic', (.8, .8, .8), .5))

COLS = {}
for n in ('1_Printed', '2_Motors', '3_Tendons', '4_Electronics', '5_Wiring', '6_Hardware', '7_Rig'):
    c = bpy.data.collections.new(n)
    scene.collection.children.link(c)
    COLS[n[2:]] = c
PRINTED = []


# ------------------------------------------------------------ mesh helpers
def obj(name, bm, material, col='Printed', parent=None, loc=None, smooth=35):
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    if bm.calc_volume(signed=True) < 0:              # recalc can pick 'inward'; that breaks booleans
        bmesh.ops.reverse_faces(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    for p in me.polygons:
        p.use_smooth = True
    me.set_sharp_from_angle(angle=rad(smooth))
    o = bpy.data.objects.new(name, me)
    if material:
        me.materials.append(M[material])
    (COLS[col] if col else scene.collection).objects.link(o)
    if parent:
        o.parent = parent
    if loc:
        o.location = loc
    return o


def box(x0, x1, y0, y1, z0, z1, bev=0, seg=2):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1)
    for v in bm.verts:
        v.co = Vector(((x0 + x1) / 2 + v.co.x * (x1 - x0), (y0 + y1) / 2 + v.co.y * (y1 - y0),
                       (z0 + z1) / 2 + v.co.z * (z1 - z0)))
    if bev:
        bmesh.ops.bevel(bm, geom=bm.edges[:], offset=bev, segments=seg, affect='EDGES', profile=.5)
    return bm


def boxes(bs, bev=0):
    out = bmesh.new()
    for b in bs:
        t = box(*b, bev)
        me = bpy.data.meshes.new('_t')
        t.to_mesh(me)
        t.free()
        out.from_mesh(me)
        bpy.data.meshes.remove(me)
    return out


def cyl(p0, p1, r, r2=None, n=32):
    p0, p1 = Vector(p0), Vector(p1)
    d = p1 - p0
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, segments=n, radius1=r, radius2=r if r2 is None else r2, depth=d.length)
    bm.transform(Matrix.Translation((p0 + p1) / 2) @ d.to_track_quat('Z', 'Y').to_matrix().to_4x4())
    return bm


def ball(p, r):
    bm = bmesh.new()
    bmesh.ops.create_icosphere(bm, subdivisions=2, radius=r)
    bm.transform(Matrix.Translation(p))
    return bm


def loft(rings):
    bm = bmesh.new()
    vs = [[bm.verts.new(p) for p in r] for r in rings]
    n = len(rings[0])
    for a, b in zip(vs, vs[1:]):
        for i in range(n):
            bm.faces.new((a[i], a[(i + 1) % n], b[(i + 1) % n], b[i]))
    bm.faces.new(vs[0][::-1])
    bm.faces.new(vs[-1])
    return bm


def prism(pts, axis, a, b):
    """Extrude a 2D polygon. axis 'X': pts are (y,z); axis 'Y': pts are (x,z)."""
    f = (lambda p, t: (t, p[0], p[1])) if axis == 'X' else (lambda p, t: (p[0], t, p[1]))
    return loft([[f(p, a) for p in pts], [f(p, b) for p in pts]])


def volume(me):
    b = bmesh.new()
    b.from_mesh(me)
    v, ok = b.calc_volume(), all(e.is_manifold for e in b.edges)
    b.free()
    return v, ok


CUT_LOG = {'cuts': 0, 'retried': 0, 'failed': []}


def boolean(o, tools, op='DIFFERENCE'):
    """Apply cutters one by one. A solver can silently skip a cut (e.g. inverted normals), so each one must change the volume."""
    for i, bm in enumerate(tools):
        t = obj('_tool', bm, None, None, parent=o)   # cutters live in the part's local space
        v0, _ = volume(o.data)
        CUT_LOG['cuts'] += 1
        for solver, nudge in (('EXACT', 0), ('FAST', 0), ('EXACT', .013), ('FAST', .013)):
            t.location = (nudge, nudge * .7, nudge * .4)
            md = o.modifiers.new('b', 'BOOLEAN')
            md.operation, md.solver, md.object = op, solver, t
            dg = bpy.context.evaluated_depsgraph_get()
            me = bpy.data.meshes.new_from_object(o.evaluated_get(dg))
            o.modifiers.clear()
            v1, ok = volume(me)
            if ok and (v1 < v0 - .2 if op != 'UNION' else v1 > v0 + .2):
                break
            bpy.data.meshes.remove(me)
            me = None
            CUT_LOG['retried'] += 1
        if me:
            old = o.data
            o.data = me
            me.name = o.name
            bpy.data.meshes.remove(old)
        else:
            CUT_LOG['failed'].append(f'{o.name}[{i}] {op}')
        bpy.data.objects.remove(t)
    for p in o.data.polygons:
        p.use_smooth = True
    o.data.set_sharp_from_angle(angle=rad(35))
    return o


def printed(o):
    PRINTED.append(o)
    return o


def curve(name, pts, r, material, col, parent=None, smooth=False):
    cu = bpy.data.curves.new(name, 'CURVE')
    cu.dimensions = '3D'
    cu.bevel_depth, cu.bevel_resolution = r, 3
    if smooth:
        s = cu.splines.new('BEZIER')
        s.bezier_points.add(len(pts) - 1)
        for bp, p in zip(s.bezier_points, pts):
            bp.co = p
            bp.handle_left_type = bp.handle_right_type = 'AUTO'
    else:
        s = cu.splines.new('POLY')
        s.points.add(len(pts) - 1)
        for sp, p in zip(s.points, pts):
            sp.co = (*p, 1)
    cu.materials.append(M[material])
    o = bpy.data.objects.new(name, cu)
    COLS[col].objects.link(o)
    o.parent = parent
    return o


def empty(name, loc=(0, 0, 0), parent=None, size=8):
    o = bpy.data.objects.new(name, None)
    o.empty_display_size = size
    COLS['Rig'].objects.link(o)
    o.parent = parent
    o.location = loc
    return o


def screw(name, p, d, parent, r=1.5, head=2.8, ln=8):
    p, d = Vector(p), Vector(d).normalized()
    s = obj(name, cyl(p, p + d * 1.8, head, n=20), 'steel', 'Hardware', parent)
    boolean(s, [cyl(p + d * .8, p + d * 3, r * .8, n=6)])
    obj(name + '_shank', cyl(p, p - d * ln, r, n=12), 'steel', 'Hardware', parent)


# ------------------------------------------------------------ rig controls
ctrl = empty('HAND_CTRL', (0, -140, 0), size=25)
VARS = {'t': 'thumb', 'i': 'index', 'm': 'middle', 'r': 'ring', 'p': 'pinky'}
for k in VARS.values():
    ctrl[k] = 0.0
    ctrl.id_properties_ui(k).update(min=0.0, max=1.0, soft_min=0.0, soft_max=1.0)
# how far each motor has turned, 0..1, in terms of the five controls
MOTOR = {'index': 'i', 'middle': 'm', 'ring': 'r', 'pinky': 'p'}


def drive(o, axis, expr):
    d = o.driver_add('rotation_euler', axis).driver
    for letter, prop in VARS.items():
        if re.search(rf'\b{letter}\b', expr):
            v = d.variables.new()
            v.name = letter
            v.targets[0].id = ctrl
            v.targets[0].data_path = f'["{prop}"]'
    d.expression = expr


ARM = empty('ARM', (0, 0, ARM_Z), size=30)
HAND = empty('HAND', (0, 0, ARM_L + 1), ARM)


# ------------------------------------------------------------ motors
def mg995(name, parent, matrix, label=-1):
    """Local: long side Z, output shaft +X on the axis (y=0, z=0)."""
    root = empty(name, parent=parent)
    root.matrix_local = matrix
    L, W, H, c = MG['L'], MG['W'], MG['H'], MG['shaft_off']   # case centre sits +c along Z from the shaft
    b = obj(name + '_case', box(-18.5, 18.5, -W / 2, W / 2, c - L / 2, c + L / 2, .8), 'servo', 'Motors', root)
    x = -18.5 + MG['tabX']
    tab = obj(name + '_tabs', box(x, x + MG['tabT'], -W / 2 + .4, W / 2 - .4, c - 27.25, c + 27.25, .4), 'servo', 'Motors', root)
    boolean(tab, [cyl((x - 5, y, c + z), (x + 9, y, c + z), 2.2, n=20) for y in (-5, 5) for z in (-24.75, 24.75)])
    obj(name + '_boss', cyl((18, 0, 0), (20, 0, 0), 6.5), 'servo', 'Motors', root)
    obj(name + '_spline', cyl((20, 0, 0), (-18.5 + MG['total'], 0, 0), 2.95, n=25), 'brass', 'Motors', root)
    obj(name + '_label', box(-12, 4, min(label * (W / 2 + .15), label * (W / 2 - .1)), max(label * (W / 2 + .15), label * (W / 2 - .1)), c - 8, c + 8), 'label', 'Motors', root)
    return root


def pulley(name, root, expr):
    piv = empty(name + '_axis', parent=root)
    prof = [(21.2, FLANGE_R), (22.8, FLANGE_R), (23.8, PULLEY_R), (26.2, PULLEY_R), (27.2, FLANGE_R), (28.8, FLANGE_R)]
    n = 64
    p = obj(name, loft([[(x, r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n)) for i in range(n)]
                        for x, r in prof]), 'pulley', 'Printed', piv)
    boolean(p, [cyl((26, 0, 0), (31, 0, 0), 4.2), cyl((19, 0, 0), (32, 0, 0), 3.1)] +
            [cyl((20, 7 * math.cos(a), 7 * math.sin(a)), (30, 7 * math.cos(a), 7 * math.sin(a)), 1.1, n=16)
             for a in (rad(90), rad(270))])
    printed(p)
    drive(piv, 0, f'{expr}*{rad(MOTOR_DEG):.5f}')      # + is anticlockwise seen from the shaft, for every finger
    return piv


T = Matrix.Translation
MIR = Matrix.Rotation(math.pi, 4, 'Z')
hw = MG['W'] / 2 + .1
# finger : (block, side) -- side +1 shaft to +X, -1 shaft to -X
SERVO = {'index': (0, 1), 'middle': (1, 1), 'pinky': (0, -1), 'ring': (1, -1)}


def shaft_z(b):
    return BLOCK_Z[b] - MG['shaft_off']


def row(b, s):
    """Which row a servo sits in: y of its centre. Upper block: the front servo's shaft points to +X. Lower block: swapped,
    so its lines pass behind the upper pulleys while all four motors still wind in the same direction."""
    return -s * hw if b == 0 else s * hw


AXIS = {}
for f, (b, s) in SERVO.items():
    m = T((0, row(b, s), shaft_z(b))) @ (MIR if s < 0 else Matrix())
    r = mg995(f'MG995_{f}', ARM, m, 1 if b else -1)
    AXIS[f] = pulley(f'pulley_{f}', r, MOTOR[f])
    for z in (-24.75, 24.75):
        for y in (-5, 5):
            screw(f'M3_{f}', (-18.5 + MG['tabX'] + MG['tabT'], y, MG['shaft_off'] + z), (1, 0, 0), r)

JOINT_LINE = (HY + 3) * (math.tan(rad(A_PROX)) + math.tan(rad(A_DIST)))      # line one joint takes up
# line both thumb joints take up: the open gaps, less the small step between the two holes that is left when a joint is closed
THUMB_LINE = sum(TH_LINE * (math.tan(rad(a[1])) + math.tan(rad(b[0])) - abs(1 / math.cos(rad(a[1])) - 1 / math.cos(rad(b[0]))))
                 for a, b in zip(TH_WEDGE, TH_WEDGE[1:]))
HUB_R = THUMB_LINE / rad(SWING_DEG)                                          # groove that winds exactly that much line
print(f'LINE finger needs {3 * JOINT_LINE:.1f} mm, pulley gives {PULLEY_R * rad(MOTOR_DEG):.1f}; '
      f'thumb needs {THUMB_LINE:.1f} mm from a groove of radius {HUB_R:.2f}')


def r_at(z):
    for (z0, r0), (z1, r1) in zip(PROFILE, PROFILE[1:]):
        if z0 <= z <= z1:
            t = (z - z0) / (z1 - z0)
            i = PROFILE.index((z0, r0))
            m0 = (r1 - PROFILE[max(i - 1, 0)][1]) / max(z1 - PROFILE[max(i - 1, 0)][0], 1e-6)
            j = min(i + 2, len(PROFILE) - 1)
            m1 = (PROFILE[j][1] - r0) / (PROFILE[j][0] - z0)
            h = z1 - z0
            return ((2 * t**3 - 3 * t**2 + 1) * r0 + (t**3 - 2 * t**2 + t) * h * m0 +
                    (-2 * t**3 + 3 * t**2) * r1 + (t**3 - t**2) * h * m1)
    return PROFILE[-1][1]


# ------------------------------------------------------------ servo frame (one print)
fr = obj('servo_frame', box(-7.9, 7.9, -19.8, 20.6, BLOCK_Z[0] + 20.6, BLOCK_Z[0] + 27.5), 'pla')
fr.parent = ARM
add = []
for hi, lo in ((0, 1),):
    add.append(box(-7.9, 7.9, -19.8, 20.6, BLOCK_Z[lo] + 20.6, BLOCK_Z[hi] - 20.6))
add.append(box(-7.9, 7.9, -19.8, 20.6, BLOCK_Z[1] - 27.5, BLOCK_Z[1] - 20.6))
add.append(box(-7.9, 7.9, 20.4, 24, BLOCK_Z[1] - 27.5, BLOCK_Z[0] + 27.5))
add.append(box(-26, 26, -21, 21, BLOCK_Z[0] + 27.3, BLOCK_Z[0] + 30.3))                # tendon guide plate
MOUNTS = (92.0, 140.5)
for z in MOUNTS:
    ri = min(r_at(z - 6), r_at(z + 6)) - WALL                                          # boss stops just short of the shell
    add.append(box(-6, 6, 23.5, .97 * math.sqrt(ri * ri - 36) - .15, z - 6, z + 6))
boolean(fr, add, 'UNION')
GUIDE = {'index': (21, -17), 'middle': (21, 14), 'pinky': (-21, 17), 'ring': (-21, -14)}
gz = BLOCK_Z[0] + 30.3
cut = [cyl((x, y, gz - 5), (x, y, gz + 2), 1.3, n=20) for x, y in GUIDE.values()]
for b in range(2):
    for z in (-24.75, 24.75):
        for s in (1, -1):
            for y in (-5, 5):
                cut.append(cyl((s * 8.5, row(b, s) + y, BLOCK_Z[b] + z), (s * 1.0, row(b, s) + y, BLOCK_Z[b] + z), 1.25, n=16))
cut += [cyl((0, 28, z), (0, 50, z), 1.25, n=16) for z in MOUNTS]
printed(boolean(fr, cut))


# ------------------------------------------------------------ forearm shell
def ering(r, z, n=96):
    return [(r * math.cos(2 * math.pi * i / n), r * .97 * math.sin(2 * math.pi * i / n), z) for i in range(n)]


def shell(name, z0, z1, floor):
    N = 40
    zs = [z0 + (z1 - z0) * i / N for i in range(N + 1)]
    o = obj(name, loft([ering(r_at(z), z) for z in zs]), 'pla', 'Printed', ARM)
    zi = [z0 + floor + (z1 + 1 - z0 - floor) * i / N for i in range(N + 1)] if floor else \
         [z0 - 1 + (z1 - z0 + 2) * i / N for i in range(N + 1)]
    boolean(o, [loft([ering(r_at(min(max(z, 0), ARM_L)) - WALL, z) for z in zi])])
    return o


cup = shell('forearm_cup', 0, SEAM, 4)
boolean(cup, [loft([ering(r_at(z) - WALL / 2 + .15, z) for z in (SEAM - 4, SEAM + 1)])])   # lap joint
BASE_FIX = [(17 * math.cos(rad(a)), 17 * math.sin(rad(a))) for a in (30, 150, 270)]   # cup, ring and lid bolt together
boolean(cup, [cyl((0, 0, -1), (0, 0, 6), 8)] + [cyl((x, y, -1), (x, y, 6), 1.7, n=24) for x, y in BASE_FIX])   # wire exit, screws
def fix_axis(d, off, a, b, r, z, n=24):
    """Cylinder along a wrist-screw axis between radial distances a and b."""
    p = lambda q: (d[0] * q + abs(d[1]) * off, d[1] * q + abs(d[0]) * off, z)
    return cyl(p(a), p(b), r, n=n)


def sector(d, off, z0, z1):
    """14 mm wide slice of the arm around a screw axis."""
    if d[1]:
        return box(off - 7, off + 7, 0, 60, z0, z1)
    return box(min(0, 60 * d[0]), max(0, 60 * d[0]), off - 7, off + 7, z0, z1)


for d, off, seat in CUP_FIX:
    # rooted in the cup wall below the lap (z 58), then stepping in to leave TAB_GAP to the shell
    tab = obj('_tab', loft([ering(r_at(z) - WALL / 2, z) for z in (43, 48, 53, 57.9)] +
                           [ering(r_at(z) - WALL - TAB_GAP, z) for z in (57.95, 62, 66, 70, CUP_TOP)]), 'pla', 'Printed', ARM)
    inner = [(42, 2.4), (44, 2.4), (52, WALL + TAB_GAP + TAB_T)] + [(z, WALL + TAB_GAP + TAB_T) for z in (58, 62, 66, 70, CUP_TOP + 1)]
    boolean(tab, [loft([ering(r_at(z) - i, z) for z, i in inner])])
    boolean(tab, [sector(d, off, 40, 80)], 'INTERSECT')
    b2 = bmesh.new()
    b2.from_mesh(tab.data)
    bpy.data.objects.remove(tab)
    boolean(cup, [b2], 'UNION')
    boolean(cup, [fix_axis(d, off, 30, 50, 1.25, CUP_FIX_Z)])                 # pilot, self-tapping M3
printed(cup)
up = shell('forearm_shell', SEAM, ARM_L, 0)
boolean(up, [loft([ering(r_at(z) - WALL / 2, z) for z in (SEAM - 3.8, SEAM + 1)])], 'UNION')
boolean(up, [loft([ering(r_at(z) - WALL, z) for z in (SEAM - 5, SEAM, SEAM + 2)])])
# front window, rounded lower corner
arc = [(-6 - 20 + 20 * math.cos(a), 76 + 20 + 20 * math.sin(a)) for a in [rad(-90 + 9 * i) for i in range(11)]]
boolean(up, [prism([(-70, 76)] + arc + [(-6, 260), (-70, 260)], 'X', -70, 70)])
boolean(up, [cyl((0, 30, z), (0, 60, z), 1.7, n=16) for z in MOUNTS])


def tab_ring(z, inset):
    if z <= ARM_L - 2:                                   # rooted in the middle of the shell wall
        rx = r_at(z) - WALL / 2
        ry = rx * .97
    else:                                                # above that, follow the collar cavity
        h = max(z - ARM_L - 1, -1)
        (z0, x0, y0), (z1, x1, y1) = COLLAR_IN[:2]
        t = (h - z0) / (z1 - z0)
        rx, ry = x0 + (x1 - x0) * t - TAB_GAP, y0 + (y1 - y0) * t - TAB_GAP
    return [((rx - inset) * math.cos(2 * math.pi * i / 96), (ry - inset) * math.sin(2 * math.pi * i / 96), z) for i in range(96)]


ztop = ARM_L + 1 + TAB_TOP
for d, off, seat in WRIST_FIX:
    tab = obj('_tab', loft([tab_ring(z, 0) for z in (186, 189, 193, 197, 200, 203, 204.9, 206, ztop)]), 'pla', 'Printed', ARM)
    # the inner face tapers out of the wall over 7 mm so the tab prints without support
    boolean(tab, [loft([tab_ring(z, i) for z, i in ((185, 1.2), (186, 1.2), (193, TAB_T), (197, TAB_T), (200, TAB_T), (203, TAB_T),
                                                     (204.9, TAB_T), (206, TAB_T), (ztop + 1, TAB_T))])])
    boolean(tab, [sector(d, off, 180, 220)], 'INTERSECT')
    b2 = bmesh.new()
    b2.from_mesh(tab.data)
    bpy.data.objects.remove(tab)
    boolean(up, [b2], 'UNION')
    boolean(up, [fix_axis(d, off, 20, 40, 1.25, ARM_L + 1 + FIX_Z)])          # pilot, self-tapping M3
for d, off, seat in CUP_FIX:
    boolean(up, [fix_axis(d, off, 40, 55, 1.7, CUP_FIX_Z), fix_axis(d, off, seat, 55, 3.3, CUP_FIX_Z)])   # clearance hole, flat for the head
printed(up)
for d, off, seat in CUP_FIX:
    screw('M3_cup', (d[0] * seat + abs(d[1]) * off, d[1] * seat + abs(d[0]) * off, CUP_FIX_Z), (*d, 0), ARM, ln=8)
for z in MOUNTS:
    screw('M3_frame', (0, r_at(z) * .97, z), (0, 1, 0), ARM, ln=12)


# ------------------------------------------------------------ fingers
def rrect(w, d, r, cy, z, s=1.0, k=6):
    pts = []
    for sx, sy, a0 in ((1, 1, 0), (-1, 1, 90), (-1, -1, 180), (1, -1, 270)):
        for i in range(k + 1):
            a = rad(a0 + 90 * i / k)
            pts.append((s * (sx * (w / 2 - r) + r * math.cos(a)), cy + s * (sy * (d / 2 - r) + r * math.sin(a)), z))
    return pts


def phalanx(name, w, z0, z1, prox, tip, wedge=(A_PROX, A_DIST), ln=HY + 3):
    """Hinge axis is local X through the origin (and through z1 at the far end). Back of hand = +Y."""
    cy = -HY
    if tip:
        rings = [rrect(w, FD, 5, cy, z0)] + [rrect(w, FD, 5, cy, z1 - 6 + 6 * math.sin(a), max(math.cos(a), .25))
                                             for a in [rad(12 * i) for i in range(7)]]
    else:
        rings = [rrect(w, FD, 5, cy, z0), rrect(w, FD, 5, cy, z1 - .3)]
    o = obj(name, loft(rings), 'pla')
    cut = []
    if not tip:
        cut.append(prism([(0, z1 + 1), (0, z1), (-14, z1 - 14 * math.tan(rad(wedge[1]))), (-14, z1 + 1)], 'X', -20, 20))
    if prox:
        cut.append(prism([(0, 0), (-14, 14 * math.tan(rad(wedge[0]))), (-14, -1), (0, -1)], 'X', -20, 20))
        cut.append(box(-2.9, 2.9, -7, 8, -2, 3.9))
        cut.append(cyl((-20, 0, 0), (20, 0, 0), 1.05, n=20))
    boolean(o, cut)
    if not tip:
        tongue = prism([(3 * math.cos(rad(a)), z1 + 3 * math.sin(rad(a))) for a in range(0, 181, 15)] +
                       [(-3, z1 - 7), (3, z1 - 7)], 'X', -2.5, 2.5)
        boolean(o, [tongue], 'UNION')
        boolean(o, [cyl((-20, 0, z1), (20, 0, z1), 1.05, n=20)])
    boolean(o, [cyl((0, -ln, z0 - 2), (0, -ln, z1 + 3), 1.1, n=16)] +
            [cyl((s * 4.4, 1.6, z0 - 2), (s * 4.4, 1.6, z1 - (4 if tip else -3)), .8, n=12) for s in (1, -1)])
    return o


def finger(name, frame_parent, frame, w, lens, wedges=None, ln=HY + 3):
    par = empty(f'{name}_mcp_frame', parent=frame_parent)
    par.matrix_local = frame
    z = 0
    for i, L in enumerate(lens):
        tip = i == len(lens) - 1
        wd = wedges[i + 1] if wedges else (A_PROX, A_DIST)
        travel = wedges[i][1] + wd[0] if wedges else A_PROX + A_DIST
        o = phalanx(f'{name}_{i + 1}', w, .3, L, True, tip, wd, ln)
        o.parent = par
        o.location = (0, 0, z)
        drive(o, 0, f'{MOTOR.get(name, "t")}*{rad(travel):.5f}')
        printed(o)
        obj(f'{name}_pin{i + 1}', cyl((-w / 2 + .6, 0, 0), (w / 2 - .6, 0, 0), 1, n=16), 'steel', 'Hardware', o)
        # the visible line across each open wedge; drawn inside this phalanx
        curve(f'{name}_line{i + 1}', [(0, -ln, 1), (0, -ln, L - 2)], .45, 'line', 'Tendons', o)
        for s in (1, -1):
            curve(f'{name}_elastic{i + 1}', [(s * 4.4, 1.6, 0), (s * 4.4, 1.6, L - 5)], .6, 'elastic', 'Tendons', o)
        par, z = o, L


def frame(origin, x, y, zc):
    m = Matrix((x, y, zc)).transposed().to_4x4()
    m.translation = origin
    return m


# ------------------------------------------------------------ palm
outline = [(-27, 12), (-38, 38), (-43, 62), (-41, 70), (-34, 75), (-13, 86), (7, 91), (29, 88), (39, 85), (41, 78), (41, 44),
           (40, 12)]
bm = prism(outline, 'Y', -PALM_Y, PALM_Y)
bmesh.ops.bevel(bm, geom=[e for e in bm.edges if abs(e.verts[0].co.y - e.verts[1].co.y) < .01], offset=3.5, segments=4,
                affect='EDGES', profile=.5)
palm = obj('palm', bm, 'pla', 'Printed', HAND)
collar = loft([[(rx * math.cos(2 * math.pi * i / 64) + ox, ry * math.sin(2 * math.pi * i / 64), z) for i in range(64)]
               for z, rx, ry, ox in ((0, 36.5, 34, 0), (8, 35.5, 33, 0), (18, 34, 18, 2))])
boolean(palm, [collar], 'UNION')
FR = {}
for f, (x, z, sp, w, lens) in FINGERS.items():
    a = rad(sp)
    FR[f] = frame(Vector((x, HY, z)), Vector((math.cos(a), 0, -math.sin(a))), Vector((0, 1, 0)),
                  Vector((math.sin(a), 0, math.cos(a))))
    c = prism([(0, -.3), (-26, -.3 - 26 * math.tan(rad(A_DIST))), (-26, 30), (0, 30)], 'X', -w / 2 - 1, w / 2 + 1)
    c.transform(FR[f])
    boolean(palm, [c])                                    # clear the palm edge out of the finger's swing
    k = phalanx('_k', w, -20, 0, False, False)
    b2 = bmesh.new()
    b2.from_mesh(k.data)
    b2.transform(FR[f])
    bpy.data.objects.remove(k)
    boolean(palm, [b2], 'UNION')
hollow = loft([[(rx * math.cos(2 * math.pi * i / 64), ry * math.sin(2 * math.pi * i / 64), z) for i in range(64)]
               for z, rx, ry in COLLAR_IN])
NOTCH = (14.5, 41.5)
ax_, ay_ = TH_AX
# one cutter for the whole notch: open at the front, round behind the hub, straight just behind the open thumb block
wall_ = [Matrix.Rotation(-rad(SWING_FROM), 3, 'Z') @ Vector((x, y, 0)) for x, y in ((44, 8.8), (5.3, 11.1))]
back_ = [math.atan2(wall_[1].y, wall_[1].x) + (math.pi - math.atan2(wall_[1].y, wall_[1].x)) * i / 24 for i in range(25)]
plan_ = [(ax_ - 12.3, -40), (62, -40), (62, ay_ + wall_[0].y), (ax_ + wall_[0].x, ay_ + wall_[0].y)] + \
        [(ax_ + 12.3 * math.cos(a), ay_ + 12.3 * math.sin(a)) for a in back_]
boolean(palm, [hollow, loft([[(*p, z) for p in plan_] for z in NOTCH])])
sgx, sgz = TH_AX[0] + SG['shaft_off'], 47.0                                    # SG90 pocket
boolean(palm, [box(sgx - 11.7, sgx + 11.7, -20, -1.6, 41, sgz + 23.2),
               box(sgx - 16.4, sgx + 16.4, -20, -1.6, sgz + 3.9, sgz + 7.4),
               box(TH_AX[0] - 6.4, TH_AX[0], -20, -1.6, 41, sgz + 1),             # room for the gear housing
               cyl((*TH_AX, 10), (*TH_AX, 16), 1.25, n=20)])   # pivot screw, from inside the wrist
# thumb frame, seen from its swing axis: open, it points sideways; the pad faces the fingertips, so it curls up towards them
t_dir, t_pad = Vector((math.cos(rad(TH_UP)), 0, math.sin(rad(TH_UP)))), Vector((-math.sin(rad(TH_UP)), 0, math.cos(rad(TH_UP))))
TF = frame(Vector((TH_R, 0, TH_Z)), t_dir.cross(t_pad), -t_pad, t_dir)
# its line: out of the knuckle, onto the hub groove at Q (turns with the thumb), off it at T (fixed), to a knot on the palm face
exitp, outp = TF @ Vector((0, -TH_LINE, -6)), TF @ Vector((0, -TH_LINE, .5))
GROOVE_Z = exitp.z
q_ang = math.atan2(exitp.y, exitp.x) + math.acos(HUB_R / math.hypot(exitp.x, exitp.y))
t_ang = rad(150)
last_ = t_ang + rad(SWING_TO)                                                  # contact point on the hub when closed
RIM = HUB_R + 1.4


def on_hub(a, r_=HUB_R, z=None):
    return Vector((r_ * math.cos(a), r_ * math.sin(a), GROOVE_Z if z is None else z))


line_off = Vector((-math.sin(t_ang), math.cos(t_ang), 0))
t_pt = Vector((*TH_AX, 0)) + on_hub(t_ang)
knot = t_pt + line_off * ((-PALM_Y - t_pt.y) / line_off.y)
boolean(palm, [cyl((ax_, ay_, GROOVE_Z - 3.8), (ax_, ay_, GROOVE_Z + 3.8), RIM + 1.3, n=72),      # room for the groove's rim
               cyl(t_pt + line_off * 5, knot + line_off * 3, 1.0, n=14), cyl(knot - line_off * 2.2, knot + line_off * 6, 2.3, n=20)])
ROUTE = {   # waypoints inside the palm (hand frame)
    'pinky': [(-19, 6, 9), (-24, 6, 45)], 'ring': [(-13, 6, 9), (-11, 6, 45)],
    'middle': [(-6, 6, 9), (-1, 6, 45)], 'index': [(1, 6, 9), (2, 6, 45), (22, 5.5, 74)]}
for f, wp in ROUTE.items():
    end = FR[f] @ Vector((0, -6.5, -10))
    ROUTE[f] = wp + [tuple(end), tuple(FR[f] @ Vector((0, -6.5, .5)))]      # right out through the knuckle face
    P = ROUTE[f]
    boolean(palm, [cyl(a, b, 1.3, n=14) for a, b in zip(P, P[1:])] + [ball(p, 1.32) for p in P[1:-1]])
for d, off, seat in WRIST_FIX:
    boolean(palm, [fix_axis(d, off, 24, 45, 1.7, FIX_Z), fix_axis(d, off, seat, 45, 3.3, FIX_Z)])   # clearance hole, flat for the head
printed(palm)
for d, off, seat in WRIST_FIX:
    screw('M3_palm', (d[0] * seat + abs(d[1]) * off, d[1] * seat + abs(d[0]) * off, FIX_Z), (*d, 0), HAND, ln=8)
for f, (x, z, sp, w, lens) in FINGERS.items():
    finger(f, HAND, FR[f], w, lens)

# ------------------------------------------------------------ thumb: the SG90 swings it, the hub groove curls it
sg = empty('SG90_thumb_joint', (sgx, 0, 0), HAND)
yc = TH_AX[1]
obj('SG90_case', box(-11.4, 11.4, yc - 6.1, yc + 6.1, sgz, sgz + 22.7, .6), 'blue', 'Motors', sg)
tabs = obj('SG90_tabs', box(-16.1, 16.1, yc - 6, yc + 6, sgz + 4.4, sgz + 6.6, .3), 'blue', 'Motors', sg)
obj('SG90_gearbox', cyl((-5.9, yc, sgz - 4), (-5.9, yc, sgz + .2), 5.9), 'blue', 'Motors', sg)
obj('SG90_spline', cyl((-5.9, yc, sgz - 6.4), (-5.9, yc, sgz - 3.9), 2.3, n=21), 'white', 'Motors', sg)
obj('SG90_label', box(-8, 8, yc - 6.25, yc - 6, sgz + 9, sgz + 19), 'label', 'Motors', sg)

tb_axis = empty('thumb_base_axis', (*TH_AX, 0), HAND)
drive(tb_axis, 2, f'{-rad(SWING_FROM):.5f}-t*{rad(SWING_DEG):.5f}')
tb = obj('thumb_base', cyl((0, 0, 15), (0, 0, 40.8), 10.5, n=64), 'pla', 'Printed', tb_axis)
# the block between hub and knuckle: tapered in plan, sloping down to the knuckle in side view
lo_, hi_ = TF @ Vector((0, HY, -6)), TF @ Vector((0, -HY - FD / 2, -4.8))
block = obj('_block', prism([(0, 15), (lo_.x - 5, 15), (lo_.x, lo_.z), (hi_.x, hi_.z), (19.5, 40.3), (0, 40.3)], 'Y', -12, 12), 'pla', 'Printed', tb_axis)
boolean(block, [loft([[(0, -10.4, z), (33, -THUMB[0] / 2, z), (33, THUMB[0] / 2, z), (0, 10.4, z)] for z in (0, 60)])], 'INTERSECT')
k = phalanx('_k', THUMB[0], -7.4, 0, False, False, TH_WEDGE[0], TH_LINE)      # any longer and it rubs on the notch floor
k.data.transform(TF)
k.parent = tb_axis
# the rim that carries the line groove (the line's middle runs at HUB_R), only at the back of the hub, running into the block along the line
rim_ = [on_hub(q_ang + (last_ + rad(8) - q_ang) * i / 40, RIM) for i in range(41)]
rim_ = [rim_[0] + Vector((math.sin(q_ang), -math.cos(q_ang), 0)) * 14] + rim_ + [Vector((0, 0, 0))]
rim = obj('_rim', loft([[(p.x, p.y, z) for p in rim_] for z in (GROOVE_Z - 3.2, GROOVE_Z + 3.2)]), 'pla', 'Printed', tb_axis)
for part in (block, k, rim):
    b2 = bmesh.new()
    b2.from_mesh(part.data)
    bpy.data.objects.remove(part)
    boolean(tb, [b2], 'UNION')
arc_ = [q_ang - rad(4) + (last_ + rad(34) - q_ang) * i / 40 for i in range(41)]
groove = loft([[(p.x, p.y, z) for p in [on_hub(a, RIM + 2) for a in arc_] + [on_hub(a, HUB_R - .45) for a in arc_[::-1]]] for z in (GROOVE_Z - 1.2, GROOVE_Z + 1.2)])
boolean(tb, [groove, cyl(on_hub(q_ang), exitp, 1.2, n=14), cyl(exitp, outp, 1.3, n=14), ball(exitp, 1.32),
             cyl((0, 0, 14), (0, 0, 22), 1.7, n=24),                         # turns on the pivot screw
             cyl((0, 0, 38.7), (0, 0, 42), 3.7, n=32), box(-3, 3, 0, 14, 38.7, 42)] +   # slot for the servo's plastic arm, open to the back
            [cyl(TF @ Vector((s_ * 4.4, 1.2, 1)), TF @ Vector((s_ * 4.4, 6.5, -9)), .9, n=12) for s_ in (1, -1)])   # elastic comes out at the back
printed(tb)
for s_ in (1, -1):
    curve('thumb_elastic0', [TF @ Vector((s_ * 4.4, 1.6, .2)), TF @ Vector((s_ * 4.4, 6, -8)), TF @ Vector((s_ * 4.4, 7, -9.5))], .6, 'elastic', 'Tendons', tb_axis)
horn = obj('SG90_horn', cyl((0, 0, 39), (0, 0, 43), 3.4), 'white', 'Motors', tb_axis)       # single arm, trimmed to 10 mm
boolean(horn, [box(-2.7, 2.7, 0, 9.9, 39, 40.5)], 'UNION')
boolean(horn, [cyl((0, 0, 40.5), (0, 0, 44), 2.35, n=21)])                   # pushed onto the servo spline
screw('M3_pivot', (*TH_AX, 11), (0, 0, -1), HAND, ln=10)
curve('tendon_thumb_base', [on_hub(q_ang + (last_ - q_ang) * i / 32) for i in range(32, 0, -1)] + [on_hub(q_ang), exitp, outp], .45, 'line', 'Tendons', tb_axis)
curve('tendon_thumb', [t_pt, knot], .45, 'line', 'Tendons', HAND)
finger('thumb', tb_axis, TF, THUMB[0], THUMB[1], TH_WEDGE, TH_LINE)

# ------------------------------------------------------------ tendons from pulleys to palm (arm frame)
hz = ARM_L + 1
for f, (b, s) in SERVO.items():
    y = row(b, s) - s * PULLEY_R
    P = [(s * 25, y, shaft_z(b)), (*GUIDE[f], gz - 3.2), (*GUIDE[f], gz + .5)] + [(p[0], p[1], p[2] + hz) for p in ROUTE[f]]
    curve(f'tendon_{f}', P, .45, 'line', 'Tendons', ARM)

# ------------------------------------------------------------ base: stand + electronics
BX, BY = 84, 52
JACK_X = -50
PCA = (-46.0, 0.0, 9.0)                      # board centre, underside
ESP = (46.0, -47.0, 27.0)                    # USB edge centre, underside; raised so jumper wires fit on the pins below
PCA_H = [(PCA[0] + x, y) for x in (-9.5, 9.5) for y in (-27.9, 27.9)]
base = obj('base_box', box(-BX, BX, -BY, BY, 0, BASE_H - 4, 5, 4), 'pla2')
boolean(base, [box(-BX + 3, BX - 3, -BY + 3, BY - 3, 3, BASE_H)])
boolean(base, [cyl((x, y, 2), (x, y, PCA[2]), 3, n=20) for x, y in PCA_H] +
        [box(ESP[0] - 9, ESP[0] + 9, y0, y1, 2, ESP[2]) for y0, y1 in ((-45, -33), (-6, 6))] +        # ESP32 stand
        [box(ESP[0] - 9, ESP[0] + 9, 8.6, 11, 2, ESP[2] + 4)] +                                       # end stop
        [cyl((0, y, 2), (0, y, BASE_H - 4), 5) for y in (-30, 30)] +                                  # props under the lid
        [cyl((x, y, 2), (x, y, BASE_H - 4), 5.5) for x, y in LID_FIX], 'UNION')
boolean(base, [cyl((x, y, 4), (x, y, 10), 1.0, n=12) for x, y in PCA_H] +
        [box(ESP[0] - 12, ESP[0] + 12, y - 2.5, y + 2.5, 20, 22) for y in (-39, 0)] +                 # zip-tie slots
        [box(ESP[0] - 6.5, ESP[0] + 6.5, -BY - 2, -BY + 4, 24, 35),                                   # USB plug
         cyl((JACK_X, -BY - 2, 17), (JACK_X, -BY + 5, 17), 6)] +
        [cyl((x, y, BASE_H - 16), (x, y, BASE_H), 1.25, n=16) for x, y in LID_FIX])
printed(base)
lid = obj('base_lid', box(-BX, BX, -BY, BY, BASE_H - 3.8, BASE_H - .8, 1), 'smoke')
boolean(lid, [cyl((0, 0, 40), (0, 0, 60), 10)] + [cyl((x, y, 40), (x, y, 60), 1.7, n=24) for x, y in LID_FIX + BASE_FIX])
for x, y in LID_FIX:
    screw('M3_lid', (x, y, BASE_H - .8), (0, 0, 1), None, ln=10)
ring = obj('mount_ring', cyl((0, 0, BASE_H - .8), (0, 0, ARM_Z), 30, 24, n=64), 'pla2')
boolean(ring, [cyl((0, 0, 40), (0, 0, 70), 10, n=64)] + [cyl((x, y, 40), (x, y, 70), 1.7, n=24) for x, y in BASE_FIX])
printed(ring)
for x, y in BASE_FIX:                        # M3 x 20 from inside the cup, nut under the lid
    screw('M3_base', (x, y, ARM_Z + 4), (0, 0, 1), None, ln=20)
    nut = obj('base_nut', cyl((x, y, BASE_H - 6.4), (x, y, BASE_H - 3.8), 3.17, n=6), 'steel', 'Hardware')
    boolean(nut, [cyl((x, y, 40), (x, y, 60), 1.15, n=16)])

E = 'Electronics'
u = empty('ESP32', ESP)                      # 38-pin dev board, 55 x 28 mm
obj('ESP_pcb', box(-14, 14, 0, 55, 0, 1.6), 'servo', E, u)
obj('ESP_module', box(-9, 9, 29, 47.5, 1.6, 4.8, .3), 'steel', E, u)
obj('ESP_antenna', box(-9, 9, 48, 54.5, 1.6, 2.4), 'servo', E, u)
obj('ESP_usb', box(-3.9, 3.9, -1.2, 4.6, 1.6, 4.3, .4), 'steel', E, u)
obj('ESP_buttons', boxes([(-9.5, -6.5, 1.5, 5.5, 1.6, 3.4), (6.5, 9.5, 1.5, 5.5, 1.6, 3.4)]), 'white', E, u)
pin_y = [50.2 - 2.54 * n for n in range(19)]
for sx in (-1, 1):
    obj('ESP_header', box(sx * 12.7 - 1.25, sx * 12.7 + 1.25, 3, 51.5, -2.5, 0), 'servo', E, u)
    obj('ESP_pins', boxes([(sx * 12.7 - .32, sx * 12.7 + .32, y - .32, y + .32, -8.5, -2.5) for y in pin_y]), 'brass', E, u)

pb = empty('PCA9685', PCA)                   # 16-channel servo driver, 62.5 x 25.4 mm; outputs face the middle
obj('PCA_pcb', box(-12.7, 12.7, -31.25, 31.25, 0, 1.6), 'pcb', E, pb)
obj('PCA_chip', box(-3.2, 1.2, -5, 5, 1.6, 2.8), 'servo', E, pb)
obj('PCA_terminal', box(-12.2, -4.5, -5.2, 5.2, 1.6, 11.6, .4), 'wblue', E, pb)
obj('PCA_cap_1000uF', cyl((-6.8, 14, 1.6), (-6.8, 14, 21), 5), 'blue', E, pb)
ch_y = [-23.5 + 13.2 * (c // 4) + 2.54 * (c % 4) for c in range(16)]
obj('PCA_outputs', boxes([(3.9, 11.7, ch_y[4 * g] - 1.27, ch_y[4 * g + 3] + 1.27, 1.6, 4.1) for g in range(4)]), 'servo', E, pb)
obj('PCA_output_pins', boxes([(5.26 + 2.54 * j - .32, 5.26 + 2.54 * j + .32, y - .32, y + .32, 4.1, 10) for y in ch_y for j in range(3)]), 'brass', E, pb)
obj('PCA_i2c', box(-7.6, 7.6, -30.6, -28.1, 1.6, 4.1), 'servo', E, pb)
obj('PCA_i2c_pins', boxes([(-6.35 + 2.54 * j - .32, -6.35 + 2.54 * j + .32, -29.67, -29.03, 4.1, 10) for j in range(6)]), 'brass', E, pb)
obj('DC_jack', cyl((JACK_X, -BY - 3, 17), (JACK_X, -BY + 9, 17), 5.8), 'servo', E)

# ------------------------------------------------------------ wiring
W = 'Wiring'
CHANNEL = {'thumb': 0, 'index': 1, 'middle': 2, 'ring': 3, 'pinky': 4}      # same as the author's firmware


def ribbon(name, pts, off, parent):
    for k_, c in enumerate(('orange', 'red', 'brown')):
        d = Vector(off) * (k_ - 1)
        curve(f'{name}_{c}', [Vector(p) + d for p in pts], .65, c, W, parent, True)


def exit_y(f):
    return (CHANNEL[f] - 2) * 2.2


for f, (b, s) in SERVO.items():
    z, yy, d = BLOCK_Z[b] - 14, row(b, s), -s        # d: side the lead leaves from, away from the shaft
    if yy < 0:      # front row: loop over the visible face, as in the reel
        pts = [(d * 19.5, yy, z), (d * 25, yy - 6, z - 8), (d * (14 - 4 * b), -25 - b, z - 24)]
        pts += [(4, -28, 82), (3, -22, 55)] if b == 0 else [(d * 4, -20, 50)]
    else:           # back row: down the back of the shell
        pts = [(d * 19.5, yy, z), (d * (24 + 3 * b), yy + 8, z - 10), (d * (22 + 3 * b), 24, 72), (d * (12 + 3 * b), 14, 36)]
    pts += [(0, exit_y(f), 15), (0, exit_y(f), 5), (0, exit_y(f), -2)]
    ribbon(f'lead_{f}', pts, (.95, .95, 0) if yy < 0 else (.95, -.95, 0), ARM)
# SG90 lead: out of the palm, down across the servos and into the cup, as in the reel
ribbon('lead_thumb', [(-20, -20, ARM_L + 3), (-30, -27, ARM_L - 12), (-27, -27, 165), (-10, -28, 138), (12, -28, 118),
                      (16, -28, 88), (10, -26, 58), (4, -14, 32), (0, exit_y('thumb'), 15), (0, exit_y('thumb'), 5), (0, exit_y('thumb'), -2)],
       (.95, .2, 0), ARM)
for f, c in CHANNEL.items():                 # down through the ring and lid, onto the driver board
    x, y, z = PCA[0] + 7.8, PCA[1] + ch_y[c], PCA[2]
    obj(f'plug_{f}', box(x - 3.8, x + 3.8, y - 1.2, y + 1.2, z + 4.2, z + 18, .2), 'servo', E, None)
    ribbon(f'base_{f}', [(0, exit_y(f), 56), (0, exit_y(f), 47), (-14, (exit_y(f) + y) / 2, 40), (x + 3, y, 36), (x, y, z + 17)], (.95, .2, 0), None)
# I2C: ESP32 pins (counted from the antenna end) to the driver's header
for j, (n, px, c, nm) in enumerate(((0, 4, 'red', '3V3_VCC'), (9, 2, 'yellow', 'GPIO26_SCL'), (10, 3, 'wblue', 'GPIO27_SDA'), (13, 0, 'brown', 'GND'))):
    a = (ESP[0] - 12.7, ESP[1] + pin_y[n], ESP[2])
    b_ = (PCA[0] - 6.35 + 2.54 * px, PCA[1] - 29.35, PCA[2])
    obj(f'plug_{nm}_esp', box(a[0] - 1.2, a[0] + 1.2, a[1] - 1.2, a[1] + 1.2, a[2] - 16.5, a[2] - 2.6, .2), 'servo', E, None)
    obj(f'plug_{nm}_pca', box(b_[0] - 1.2, b_[0] + 1.2, b_[1] - 1.2, b_[1] + 1.2, b_[2] + 4.2, b_[2] + 18, .2), 'servo', E, None)
    curve(f'i2c_{nm}', [(a[0], a[1], a[2] - 16), (a[0] - 5, a[1], 9), (12, -12 + 1.6 * j, 9), (-12, -17 - 1.2 * j, 9 + j), (-27, -36 - 1.6 * j, 16 + 2 * j), (b_[0] + 4, b_[1] - 6, 33 + 1.5 * j),
                        (b_[0], b_[1], b_[2] + 17)], .65, c, W, None, True)
for c, dy, dx in (('red', 2.5, -3), ('brown', -2.5, 3)):
    curve(f'power_{c}', [(JACK_X + dx, -BY + 9, 17), (JACK_X - 10 + dx, -37, 18), (-65 + dx * .4, -14, 18), (-63, dy, 16), (-57.5, dy, 15)], 1.0, c, W, None, True)

# ------------------------------------------------------------ demo animation (24 fps)
FIST = dict(thumb=1, index=1, middle=1, ring=1, pinky=1)
PEACE = dict(thumb=1, ring=1, pinky=1)
KEYS = [(1, {}), (20, {}), (34, FIST), (50, FIST), (62, PEACE), (80, PEACE), (92, {}), (104, dict(thumb=1)), (118, dict(thumb=1)), (130, {}),
        (138, dict(index=1)), (146, dict(index=1, middle=1)), (154, dict(index=1, middle=1, ring=1)),
        (162, dict(index=1, middle=1, ring=1, pinky=1)), (172, dict(index=1, middle=1, ring=1, pinky=1)), (186, {}), (200, {})]
for fr_, vals in KEYS:
    for k_ in VARS.values():
        ctrl[k_] = float(vals.get(k_, 0))
        ctrl.keyframe_insert(f'["{k_}"]', frame=fr_)
scene.frame_start, scene.frame_end = 1, 200
scene.frame_set(1)

# ------------------------------------------------------------ studio
floor = bpy.data.meshes.new('floor')
floor.from_pydata([(-2000, -1500, -.2), (2000, -1500, -.2), (2000, 1500, -.2), (-2000, 1500, -.2)], [], [(0, 1, 2, 3)])
fo = bpy.data.objects.new('floor', floor)
floor.materials.append(mat('Floor', (.16, .17, .19), .7))
scene.collection.objects.link(fo)
w = bpy.data.worlds.new('w')
scene.world = w
w.use_nodes = True
w.node_tree.nodes['Background'].inputs[0].default_value = (.5, .55, .62, 1)
w.node_tree.nodes['Background'].inputs[1].default_value = .35
for n, p, e, s in (('key', (-500, -700, 800), 1.1e7, 350), ('fill', (650, -550, 350), 4e6, 400), ('rim', (250, 700, 700), 8e6, 300)):
    l = bpy.data.lights.new(n, 'AREA')
    l.energy, l.size = e, s
    o = bpy.data.objects.new(n, l)
    o.location = p
    o.rotation_euler = (Vector((0, 0, 220)) - Vector(p)).to_track_quat('-Z', 'Y').to_euler()
    scene.collection.objects.link(o)
cam = bpy.data.objects.new('Camera', bpy.data.cameras.new('Camera'))
cam.data.clip_end = 10000
cam.data.clip_start = 1
cam.data.lens = 60
cam.location = (260, -1000, 330)
cam.rotation_euler = (Vector((0, 0, 222)) - cam.location).to_track_quat('-Z', 'Y').to_euler()
scene.collection.objects.link(cam)
scene.camera = cam
scene.render.fps = 24

# ------------------------------------------------------------ STL export (local coordinates, mm)
os.makedirs(os.path.join(OUT, 'stl'), exist_ok=True)
bad = []
for o in PRINTED:
    b = bmesh.new()
    b.from_mesh(o.data)
    nm = sum(not e.is_manifold for e in b.edges)
    print(f'PART {o.name:16s} faces {len(b.faces):6d} non-manifold {nm:3d} vol {abs(b.calc_volume()) / 1000:7.1f} cm3')
    if nm:
        bad.append(o.name)
    b.free()
    for x in bpy.context.selected_objects:
        x.select_set(False)
    o.select_set(True)
    mw = o.matrix_world.copy()
    par = o.parent
    tmp = bpy.data.objects.new('_exp', o.data)
    scene.collection.objects.link(tmp)
    o.select_set(False)
    tmp.select_set(True)
    bpy.ops.wm.stl_export(filepath=os.path.join(OUT, 'stl', o.name + '.stl'), export_selected_objects=True,
                          use_scene_unit=False, apply_modifiers=False)
    bpy.data.objects.remove(tmp)
print('CUTS:', CUT_LOG)
print('NON-MANIFOLD PARTS:', bad or 'none')
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, 'robot_arm.blend'))
print('SAVED')
