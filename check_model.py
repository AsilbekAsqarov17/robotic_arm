"""Fit check. Run: blender -b robot_arm.blend -P check_model.py -- [frames ...] [wires] [assembly] [winding] [poses] [drive]
     [thumbline] [insert]
Lists solid pairs that intersect by more than 5 mm3. Every screw must bite into its own part and touch nothing else."""
import bpy, bmesh, sys
from mathutils import Matrix
from mathutils.bvhtree import BVHTree
s = bpy.context.scene
C = bpy.data.collections
solids = [o for c in ('1_Printed', '2_Motors', '4_Electronics', '6_Hardware') for o in C[c].objects if o.type == 'MESH']
wires = list(C['5_Wiring'].objects) + [o for o in C['3_Tendons'].objects if o.name.startswith('tendon')]
SCREW = {'M3_frame': 'servo_frame', 'M3_base': 'base_nut', 'M3_palm': 'forearm_shell', 'M3_lid': 'base_box',
         'M3_cup': 'forearm_cup', 'M3_pivot': 'palm'}   # rest: servo_frame

def base(n): return n.split('.')[0].replace('_shank', '')
def target(o): return SCREW.get(base(o.name), 'servo_frame') if o.name.startswith('M3_') else None
def fam(o):                       # servo sub-parts belong to one body; boards are one body each
    p = o.parent
    if o.name.startswith('M3_'): return 'screw' + o.name.replace('_shank', '')
    return p.name if p and p.name.startswith(('MG995', 'SG90', 'ESP32', 'PCA9685')) else o.name
def mated(a, c):                  # a plug is meant to sit over its pins
    return any(x.name.startswith('plug_') and '_pins' in y.name for x, y in ((a, c), (c, a)))
def tree(o, dg, off=None):
    b = bmesh.new()
    if o.type == 'CURVE':
        e = o.evaluated_get(dg); b.from_mesh(e.to_mesh()); e.to_mesh_clear()
    else:
        b.from_mesh(o.data)
    bmesh.ops.triangulate(b, faces=b.faces)          # before turning the part: afterwards, triangles can cover its holes
    b.transform((Matrix.Translation(off) if off else Matrix()) @ o.matrix_world)
    cs = [v.co for v in b.verts]
    t = (BVHTree.FromBMesh(b), [min(c[i] for c in cs) for i in range(3)], [max(c[i] for c in cs) for i in range(3)])
    b.free()
    return t
def touch(A, B):
    return not any(A[1][k] > B[2][k] or B[1][k] > A[2][k] for k in range(3)) and bool(A[0].overlap(B[0]))
def common(a, c):
    m = a.modifiers.new('x', 'BOOLEAN'); m.operation = 'INTERSECT'; m.solver = 'EXACT'; m.object = c
    me = a.evaluated_get(bpy.context.evaluated_depsgraph_get()).to_mesh()
    b = bmesh.new(); b.from_mesh(me); v = abs(b.calc_volume()); b.free()
    a.modifiers.remove(m)
    return v

def run(frame):
    s.frame_set(frame)
    dg = bpy.context.evaluated_depsgraph_get()
    D = {o: tree(o, dg) for o in solids}
    out, bite = [], {o.name: 0 for o in solids if o.name.startswith('M3_') and '_shank' in o.name}
    for i, a in enumerate(solids):
        for c in solids[i + 1:]:
            if fam(a) == fam(c) or mated(a, c) or not touch(D[a], D[c]): continue
            v = common(a, c)
            for x, y in ((a, c), (c, a)):
                if target(x) and base(y.name) == target(x) and '_shank' in x.name:
                    bite[x.name] = v
                    break
            else:
                if v > 5: out.append((round(v, 1), a.name, c.name))
    loose = [n for n, v in bite.items() if v < 5]
    print(f'frame {frame}: {len(out)} clashes; {len(bite) - len(loose)}/{len(bite)} screws bite; loose: {loose or "none"}')
    for x in sorted(out, reverse=True): print('  CLASH', *x)
    if frame == 1:                # can the palm slide on over the tabs?
        p, f = bpy.data.objects['palm'], D[bpy.data.objects['forearm_shell']]
        print('  palm slides on:', not any(touch(tree(p, dg, (0, 0, h)), f) for h in (0, 1, 2, 4, 6, 8, 10)))

def run_assembly():
    """Lower the loaded shell (servos, frame, pulleys, screws) into the cup: nothing may catch on the way.
    Starts at 0.01 mm because fully seated halves rest on each other at the seam."""
    s.frame_set(1)
    dg = bpy.context.evaluated_depsgraph_get()
    cup = tree(bpy.data.objects['forearm_cup'], dg)
    hand = set(bpy.data.objects['HAND'].children_recursive)
    load = [o for o in bpy.data.objects['ARM'].children_recursive if o in solids and o not in hand
            and o.name != 'forearm_cup' and not o.name.startswith(('M3_base', 'M3_cup', 'M3_palm'))]
    stuck = {(h, o.name) for h in (.01, .5, 1, 2, 3, 4, 6, 8, 10, 13, 16, 20, 25, 30, 40, 50) for o in load if touch(tree(o, dg, (0, 0, h)), cup)}
    print(f'  loaded shell ({len(load)} parts) drops into cup:', not stuck, sorted(stuck)[:12])

def run_winding():
    """Turn each finger servo the way the firmware closes it (anticlockwise seen from the shaft): every line must be pulled in."""
    from mathutils import Vector
    s.frame_set(1)
    ok = True
    for f in ('index', 'middle', 'ring', 'pinky'):
        root, line = bpy.data.objects[f'MG995_{f}'], bpy.data.objects[f'tendon_{f}']
        p = [line.matrix_world @ Vector(q.co[:3]) for q in line.data.splines[0].points[:2]]
        shaft = (root.matrix_world.to_3x3() @ Vector((1, 0, 0))).normalized()
        arm = p[0] - root.matrix_world.translation
        pull = -shaft.cross(arm).dot((p[1] - p[0]).normalized())        # mm of line wound per radian
        axis = bpy.data.objects[f'pulley_{f}_axis']
        s.frame_set(42)
        turned = axis.rotation_euler.x
        s.frame_set(1)
        good = pull > 0 and turned > 0
        ok &= good
        print(f'  WIND {f}: {pull:+.1f} mm per radian, model turns {turned:+.2f} rad {"ok" if good else "WRONG WAY"}')
    print('  all fingers wind in:', ok)

def run_poses(n=17, m=6):
    """The thumb and the fingers move independently, so try the thumb's whole swing against the fingers' whole curl."""
    ctrl = bpy.data.objects['HAND_CTRL']
    ctrl.animation_data_clear()
    thumb = [bpy.data.objects[k] for k in ('thumb_base', 'thumb_1', 'thumb_2')]
    rest = [o for o in solids if o not in thumb and not o.name.startswith('thumb_') and base(o.name) != 'M3_pivot' and
            (o.name.startswith(('palm', 'SG90', 'M3_palm', 'forearm_shell')) or o.name[:-2] in ('index', 'middle', 'ring', 'pinky'))]
    bad, tried = {}, 0
    for i in range(n):
        for j in range(m):
            ctrl['thumb'] = i / (n - 1)
            for f in ('index', 'middle', 'ring', 'pinky'): ctrl[f] = j / (m - 1)
            ctrl.update_tag()
            bpy.context.view_layer.update()
            dg = bpy.context.evaluated_depsgraph_get()
            T, R = {o: tree(o, dg) for o in thumb}, {o: tree(o, dg) for o in rest}
            tried += 1
            for x, a in enumerate(thumb):
                for c in rest + (thumb[x + 1:] if j == 0 else []):
                    if touch(T[a], T[c] if c in T else R[c]):
                        v = min(common(a, c), common(c, a))          # flush faces can give a false volume one way round
                        if v > .2: bad.setdefault((a.name, c.name), []).append((round(v), f'thumb {i / (n - 1):.2f} fingers {j / (m - 1):.2f}'))
    print(f'  thumb sweep: {tried} poses, {len(bad)} clashing pairs')
    for k, v in bad.items(): print('  CLASH', *k, len(v), 'poses, worst', max(v))

def run_thumb_drive():
    """Turn one part a few degrees by itself: it must hit the part that drives or stops it. 0 mm3 where it should be free."""
    import math
    ctrl = bpy.data.objects['HAND_CTRL']
    ctrl.animation_data_clear()
    O = bpy.data.objects
    def swing(t):
        ctrl['thumb'] = t
        ctrl.update_tag()
        bpy.context.view_layer.update()
        return math.degrees(O['thumb_base_axis'].rotation_euler.z)
    def hit(t, part, deg, other):
        O[part].rotation_euler.z = math.radians(deg)
        swing(t)
        v = min(common(O[other], O[part]), common(O[part], O[other]))
        O[part].rotation_euler.z = 0
        return round(v, 1)
    res = [('servo arm turns the thumb base', min(hit(0, 'SG90_horn', d, 'thumb_base') for d in (4, -4)) > .1 and hit(0, 'SG90_horn', 0, 'thumb_base') < .1),
           ('palm wall is close behind the open thumb', hit(0, 'thumb_base', 7, 'palm') > .1 and hit(0, 'thumb_base', 0, 'palm') < .1)]
    for n, ok in res: print('  thumb drive:', n, 'ok' if ok else 'WRONG')
    print(f'  thumb drive: base goes from {-swing(0):.0f} to {-swing(1):.0f} degrees in front of the palm plane')

def run_thumb_line():
    """The thumb's line and elastic must have a free way through the plastic, and the swing must wind the line in."""
    from mathutils import Vector
    import math
    ctrl = bpy.data.objects['HAND_CTRL']
    ctrl.animation_data_clear()
    names = ('palm', 'thumb_base', 'thumb_1', 'thumb_2')
    curves = [o for o in bpy.data.objects if o.name.startswith(('thumb_line', 'thumb_elastic'))]
    def tube(o, a, b, skip):      # the line lies on the hub by design, so start just after it leaves the hub
        a, b = o.matrix_world @ a, o.matrix_world @ b
        a = a + (b - a).normalized() * skip
        m = bmesh.new()
        bmesh.ops.create_cone(m, cap_ends=True, segments=10, radius1=.45, radius2=.45, depth=(b - a).length)
        m.transform(Matrix.Translation((a + b) / 2) @ (b - a).to_track_quat('Z', 'Y').to_matrix().to_4x4())
        cs = [v.co for v in m.verts]
        t = (BVHTree.FromBMesh(m), [min(c[i] for c in cs) for i in range(3)], [max(c[i] for c in cs) for i in range(3)])
        m.free()
        return t
    blocked = set()
    for t in (0.0, .25, .5, .75, 1.0):
        ctrl['thumb'] = t
        ctrl.update_tag()
        bpy.context.view_layer.update()
        dg = bpy.context.evaluated_depsgraph_get()
        P = {n: tree(bpy.data.objects[n], dg) for n in names}
        # each curve against its own part: between the parts, line and elastic are drawn straight across the open joints
        blocked |= {(o.name, o.parent.name, t) for o in curves if o.parent.name in names and touch(tree(o, dg), P[o.parent.name])}
        for name in ('tendon_thumb_base', 'tendon_thumb'):
            o = bpy.data.objects[name]
            q = [Vector(x.co[:3]) for x in o.data.splines[0].points]
            q = q[-3:] if name == 'tendon_thumb_base' else q
            for i, (a, b) in enumerate(zip(q, q[1:])):
                blocked |= {(name, n, t) for n in ('palm', 'thumb_base') if touch(tube(o, a, b, 3.0 if i == 0 else 0), P[n])}
    blocked = sorted(blocked)
    print('  thumb line and elastic run free:', not blocked, blocked)
    # line the open joints need, measured across the gaps, against the line the spool winds in
    def state(t):
        ctrl['thumb'] = t
        ctrl.update_tag()
        bpy.context.view_layer.update()
        O = bpy.data.objects
        F, A, B_ = O['thumb_mcp_frame'].matrix_world, O['thumb_1'].matrix_world, O['thumb_2'].matrix_world
        ln = -O['thumb_line1'].data.splines[0].points[0].co[1]
        tan = lambda d: math.tan(math.radians(d))
        p = [F @ Vector((0, -ln, -ln * tan(15))), A @ Vector((0, -ln, ln * tan(30))), A @ Vector((0, -ln, 27.5 - ln * tan(40))), B_ @ Vector((0, -ln, ln * tan(45)))]
        return (p[0] - p[1]).length + (p[2] - p[3]).length, -O['thumb_base_axis'].rotation_euler.z
    line = [Vector(x.co[:3]) for x in bpy.data.objects['tendon_thumb_base'].data.splines[0].points][-3]          # Q, where the line enters the block
    leave = bpy.data.objects['tendon_thumb'].data.splines[0].points[0].co                                        # T, fixed in the hand
    r_, o_ = math.hypot(*line[:2]), bpy.data.objects['thumb_base_axis'].location
    for t in (0.0, .5, 1.0):
        need, turn = state(t)
        wrap = math.atan2(leave[1] - o_.y, leave[0] - o_.x) - math.atan2(line.y, line.x) + turn
        if t == 0: n0, w0 = need, wrap
        print(f'  thumb line, thumb {t}: joints need {n0 - need:.1f} mm, hub has wound in {(wrap - w0) * r_:.1f} mm ({math.degrees(wrap):.0f} degrees on the hub)')

def run_insert():
    """SG90, its plastic arm and the thumb are put together first. Turned 60 degrees forward, the unit slides into the palm from the
    front; there the thumb is turned back to its closed position (from closed to open is covered by the pose check)."""
    import math
    from mathutils import Matrix, Vector
    s.frame_set(1)
    axis = bpy.data.objects['thumb_base_axis']
    axis.driver_remove('rotation_euler', 2)
    unit = [o for o in solids if o.name.startswith(('SG90', 'thumb_'))]
    stuck = set()
    for turn, shift in [(60, d) for d in (0, .05, .2, .5, 1, 2, 4, 6, 9, 13, 18, 24, 32, 42)] + [(a, 0) for a in (54, 48, 42, 36, 30)]:
        axis.rotation_euler.z = -math.radians(turn)
        bpy.context.view_layer.update()
        dg = bpy.context.evaluated_depsgraph_get()
        P = tree(bpy.data.objects['palm'], dg)
        stuck |= {(turn, shift, o.name) for o in unit if touch(tree(o, dg, Vector((0, -shift, 0))), P)}
    print(f'  thumb unit ({len(unit)} parts) slides into the palm and turns back:', not stuck, sorted(stuck)[:8])

def run_wires():
    s.frame_set(1)
    dg = bpy.context.evaluated_depsgraph_get()
    D = {o: tree(o, dg) for o in solids}
    hits = {}
    for w in wires:
        T = tree(w, dg)
        for o in solids:
            if touch(T, D[o]): hits.setdefault(w.name.rsplit('_', 1)[0] if w.name.startswith(('lead', 'base')) else w.name, set()).add(fam(o))
    for k, v in sorted(hits.items()): print('  WIRE', k, '->', ', '.join(sorted(v)))

args = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else ['1', '27', '42', '70', '98', '112', '166', 'wires', 'assembly', 'winding', 'poses', 'drive', 'thumbline', 'insert']
for a in args:
    {'wires': run_wires, 'assembly': run_assembly, 'winding': run_winding, 'poses': run_poses, 'drive': run_thumb_drive,
     'thumbline': run_thumb_line, 'insert': run_insert}[a]() if a.isalpha() else run(int(a))
