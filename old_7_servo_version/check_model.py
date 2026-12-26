"""Fit check. Run: blender -b robot_arm.blend -P check_model.py -- [frames ...] [wires] [assembly]
Lists solid pairs that intersect by more than 5 mm3. Every screw must bite into its own part and touch nothing else."""
import bpy, bmesh, sys
from mathutils import Matrix
from mathutils.bvhtree import BVHTree
s = bpy.context.scene
C = bpy.data.collections
solids = [o for c in ('1_Printed', '2_Motors', '4_Electronics', '6_Hardware') for o in C[c].objects if o.type == 'MESH']
wires = [o for o in C['5_Wiring'].objects]
SCREW = {'M3_frame': 'servo_frame', 'M3_wrist': 'base_box', 'M3_palm': 'forearm_shell', 'M3_lid': 'base_box',
         'M3_cup': 'forearm_cup'}   # rest: servo_frame

def base(n): return n.split('.')[0].replace('_shank', '')
def target(o): return SCREW.get(base(o.name), 'servo_frame') if o.name.startswith('M3_') else None
def fam(o):                       # servo sub-parts belong to one body; boards are one body each
    p = o.parent
    if o.name.startswith('M3_'): return 'screw' + o.name.replace('_shank', '')
    return p.name if p and p.name.startswith(('MG995', 'SG90', 'Arduino', 'Servo_power')) else o.name
def tree(o, dg, off=None):
    b = bmesh.new()
    if o.type == 'CURVE':
        e = o.evaluated_get(dg); b.from_mesh(e.to_mesh()); e.to_mesh_clear()
    else:
        b.from_mesh(o.data)
    b.transform((Matrix.Translation(off) if off else Matrix()) @ o.matrix_world)
    bmesh.ops.triangulate(b, faces=b.faces)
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
            if fam(a) == fam(c) or not touch(D[a], D[c]): continue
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
    load = [o for o in bpy.data.objects['ARM_ROT'].children_recursive if o in solids and o not in hand
            and o.name != 'forearm_cup' and not o.name.startswith(('servo_horn', 'M3_cup', 'M3_palm'))]
    stuck = {(h, o.name) for h in (.01, .5, 1, 2, 3, 4, 6, 8, 10, 13, 16, 20, 25, 30, 40, 50) for o in load if touch(tree(o, dg, (0, 0, h)), cup)}
    print(f'  loaded shell ({len(load)} parts) drops into cup:', not stuck, sorted(stuck)[:12])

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

args = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else ['1', '42', '70', '124', '156', 'wires', 'assembly']
for a in args:
    {'wires': run_wires, 'assembly': run_assembly}[a]() if a.isalpha() else run(int(a))
