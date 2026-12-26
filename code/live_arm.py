"""Runs inside Blender. hand_control.py --simulate starts it; you do not run this file yourself.

It receives the finger positions from hand_control.py and moves the 3D arm.
"""
import json
import socket
import sys

import bpy
from mathutils import Vector

program = ("127.0.0.1", int(sys.argv[sys.argv.index("--") + 1]))
link = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
link.bind(("127.0.0.1", 0))
link.setblocking(False)

ctrl = bpy.data.objects["HAND_CTRL"]
ctrl.animation_data_clear()                      # the demo animation would fight with your hand


def set_view():
    """Show only the arm, seen from the palm side, as large as the window allows."""
    window = bpy.context.window_manager.windows[0]
    area = max((a for a in window.screen.areas if a.type == "VIEW_3D"), key=lambda a: a.width * a.height)
    space = area.spaces.active
    space.shading.type = "MATERIAL"
    space.overlay.show_overlays = False
    space.show_gizmo = False
    space.clip_start, space.clip_end, space.lens = 1, 10000, 60
    target, eye = Vector((0, 0, 232)), Vector((330, -1000, 330))
    view = space.region_3d
    view.view_perspective = "PERSP"
    view.view_location = target
    view.view_rotation = (eye - target).to_track_quat("Z", "Y")
    view.view_distance = 520
    region = next(r for r in area.regions if r.type == "WINDOW")
    with bpy.context.temp_override(window=window, area=area, region=region):
        bpy.ops.screen.screen_full_area(use_hide_panels=True)


def follow():
    newest = None
    while True:
        try:
            newest = link.recv(1024)
        except BlockingIOError:
            break
        except ConnectionResetError:             # Windows reports this when the other program has stopped
            continue
    if newest:
        fingers = json.loads(newest)
        if fingers.get("quit"):
            bpy.ops.wm.quit_blender()
            return None
        for finger, share in fingers.items():
            ctrl[finger] = float(share)
        ctrl.update_tag()
        for window in bpy.context.window_manager.windows:
            for area in window.screen.areas:
                if area.type == "VIEW_3D":
                    area.tag_redraw()
    return 1 / 60


def start():
    set_view()
    link.sendto(b"ready", program)
    bpy.app.timers.register(follow)


bpy.app.timers.register(start, first_interval=0.5)
