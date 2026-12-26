"""Render stills. Run: blender -b robot_arm.blend -P render_views.py -- [view ...]"""
import bpy, sys, os
from mathutils import Vector

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'renders')
os.makedirs(OUT, exist_ok=True)
s = bpy.context.scene
s.render.engine = 'CYCLES'
s.cycles.samples = 48
s.cycles.use_denoising = True
prefs = bpy.context.preferences.addons['cycles'].preferences
for t in ('OPTIX', 'CUDA', 'HIP', 'ONEAPI'):
    try:
        prefs.compute_device_type = t
        prefs.get_devices()
        if any(d.type == t for d in prefs.devices):
            for d in prefs.devices:
                d.use = True
            s.cycles.device = 'GPU'
            break
    except TypeError:
        pass
s.view_settings.view_transform = 'AgX'
VIEWS = {  # camera, target, lens, frame, size, hidden objects
    'front_open': ((120, -1050, 300), (0, 0, 228), 62, 1, (900, 1200), ()),
    'front_fist': ((120, -1050, 300), (0, 0, 228), 62, 42, (900, 1200), ()),
    'back': ((-520, 900, 380), (0, 0, 228), 62, 1, (900, 1200), ()),
    'servo_bay': ((230, -430, 260), (0, 0, 185), 62, 1, (1000, 1200), ()),
    'hand': ((150, -480, 400), (10, 0, 355), 62, 1, (1000, 1200), ()),
    'thumb_closed': ((330, -430, 390), (8, -20, 325), 80, 112, (1000, 1000), ()),
    'thumb_fist': ((330, -430, 390), (8, -20, 325), 80, 42, (1000, 1000), ()),
    'wrist_joint': ((330, 420, 330), (0, 0, 262), 80, 1, (1100, 900), ()),
    'wrist_tabs': ((330, 420, 400), (0, 0, 250), 80, 1, (1100, 900), ('HAND',)),
    'cup_joint': ((330, 420, 190), (0, 0, 125), 80, 1, (1100, 900), ()),
    'cup_tabs': ((330, 420, 300), (0, 0, 120), 80, 1, (1100, 900), ('HAND', 'forearm_shell')),
    'base': ((230, -420, 300), (0, 0, 40), 52, 1, (1300, 900), ()),
    'electronics': ((60, -330, 420), (0, 0, 15), 52, 1, (1300, 1000), ('base_lid', 'mount_ring', 'M3_lid*', 'M3_base*', 'base_nut*', 'ARM')),
}
want = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else list(VIEWS)
GROUPS = {'ARM': 'ARM', 'HAND': 'HAND'}
cam = s.camera
for v in want:
    p, t, lens, f, size, hide = VIEWS[v]
    s.frame_set(f)
    cam.location = p
    cam.rotation_euler = (Vector(t) - Vector(p)).to_track_quat('-Z', 'Y').to_euler()
    cam.data.lens = lens
    s.render.resolution_x, s.render.resolution_y = size
    hid = [o for h in hide for o in (bpy.data.objects[GROUPS[h]].children_recursive if h in GROUPS else
                                   [x for x in bpy.data.objects if x.name.startswith(h[:-1])] if h.endswith('*') else [bpy.data.objects[h]])]
    for o in hid:
        o.hide_render = True
    s.render.filepath = os.path.join(OUT, v + '.png')
    bpy.ops.render.render(write_still=True)
    for o in hid:
        o.hide_render = False
