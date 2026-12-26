"""Copy your hand's movement to the robot hand, using the webcam.

    python hand_control.py --camera-only     try the hand tracking, no robot needed
    python hand_control.py --simulate        the 3D arm in Blender copies your hand, no robot needed
    python hand_control.py --setup           check which way each motor turns (finger lines OFF)
    python hand_control.py --sliders         move the fingers with the mouse
    python hand_control.py --limit 30        copy your hand, but close only 30 % of the way
    python hand_control.py                   copy your hand

Keys in the camera window: 1 = learn my hand (three poses, 12 seconds), Space = pause, Esc = quit.
"""
import argparse
import base64
import hashlib
import json
import math
import shutil
import socket
import statistics
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
SETTINGS_FILE = HERE / "hand_settings.json"
ARM_MODEL = HERE.parent / "robot_arm.blend"

# Google's ready-trained hand tracking model. It is downloaded once, the first time it is needed.
MODEL_FILE = HERE / "hand_landmarker.task"
MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
             "hand_landmarker/float16/1/hand_landmarker.task")
MODEL_MD5 = "FTGEMOo4UWcP6ZFBFqnPrQ=="

FINGERS = ("thumb", "index", "middle", "ring", "pinky")      # same order as servo board outputs 0 to 4

DEFAULTS = {
    "version": 4,
    # Motor angles in degrees, 0 to 180. "--setup" swaps open and closed if a motor turns the wrong way.
    "motors": {
        "thumb": {"open": 65, "closed": 110},         # its base turns with the motor, 45 degrees
        "index": {"open": 10, "closed": 170},
        "middle": {"open": 10, "closed": 170},
        "ring": {"open": 10, "closed": 170},
        "pinky": {"open": 10, "closed": 170},
    },
    # What the camera measures on your own hand, two readings each (see "measure"). Key 1 replaces these.
    "hand": {
        "thumb": {"open": [1.9, 130], "closed": [0.4, 50]},
        "index": {"open": [65, 1.85], "closed": [250, 0.9]},
        "middle": {"open": [65, 2.0], "closed": [250, 0.9]},
        "ring": {"open": [65, 1.85], "closed": [250, 0.9]},
        "pinky": {"open": [65, 1.6], "closed": [250, 0.9]},
    },
}

EDGE = 0.08             # the first and last 8 % count as fully open and fully closed
THUMB_CURVE = 1.8       # above 1: a thumb resting beside the hand stays mostly open
CALM, QUICK = 1.5, 1.5  # smoothing: larger CALM = less delay but more shaking; larger QUICK = less delay in fast moves
DEAD_ZONE = 0.02        # changes smaller than this are ignored, so the motors do not buzz
LOST_HAND = 1.0         # seconds without seeing a hand before the robot hand opens
WINDOW = "Robot hand"
MOTOR_SPEED = 360       # degrees per second, the same as STEP in arm_firmware.ino


# ------------------------------------------------------------------ settings
def load_settings(path=SETTINGS_FILE):
    settings = json.loads(json.dumps(DEFAULTS))
    if path.exists():
        saved = json.loads(path.read_text(encoding="utf-8"))
        version = saved.get("version", 1)
        if version < 4:                                      # the thumb was redesigned: its motor turns less now
            saved.get("motors", {}).pop("thumb", None)
        if version < 2:                                      # the hand is measured in another way since version 2
            saved.pop("hand", None)
        for group in ("motors", "hand"):
            for finger, values in settings[group].items():
                values.update(saved.get(group, {}).get(finger, {}))
    for finger, m in settings["motors"].items():
        if not all(0 <= m[k] <= 180 for k in ("open", "closed")):
            sys.exit(f"{path.name}: the {finger} motor angles must be between 0 and 180.")
    return settings


def save_settings(settings, path=SETTINGS_FILE):
    path.write_text(json.dumps(settings, indent=2) + "\n", encoding="utf-8")


# ------------------------------------------------------------------ measuring your hand
def subtract(a, b):
    return tuple(p - q for p, q in zip(a, b))


def dot(a, b):
    return sum(p * q for p, q in zip(a, b))


def length(v):
    return math.sqrt(dot(v, v))


def angle_between(a, b):
    size = length(a) * length(b)
    if size == 0:
        return 0.0
    return math.degrees(math.acos(max(-1.0, min(1.0, dot(a, b) / size))))


def measure(found, width, height):
    """Two readings per finger. Each has its own errors, so together they are steadier than either alone.

    found: MediaPipe's 21 points, once in the picture and once in 3D. Works for the left and the right hand.
    Fingers: total bend in degrees (3D), and the distance from wrist to fingertip in palm lengths (picture).
    Thumb: how far its tip is towards the thumb side, 0 = pinky knuckle and 1 = index knuckle (picture),
           and the angle between the thumb and the direction to the pinky (3D).
    """
    flat = [(p.x * width, p.y * height, p.z * width) for p in found[0]]
    solid = [(p.x, p.y, p.z) for p in found[1]]
    palm = length(subtract(flat[9], flat[0])) or 1.0
    values = {}
    for finger, first in (("index", 5), ("middle", 9), ("ring", 13), ("pinky", 17)):
        chain = [solid[0]] + solid[first:first + 4]
        bones = [subtract(b, a) for a, b in zip(chain, chain[1:])]
        bend = sum(angle_between(a, b) for a, b in zip(bones, bones[1:]))
        values[finger] = [bend, length(subtract(flat[first + 3], flat[0])) / palm]
    across = subtract(flat[5], flat[17])
    sideways = dot(subtract(flat[4], flat[17]), across) / (dot(across, across) or 1.0)
    values["thumb"] = [sideways, angle_between(subtract(solid[4], solid[1]), subtract(solid[17], solid[5]))]
    return values


def to_curls(values, hand):
    """Turn the readings into 0 (open) to 1 (closed)."""
    curls = {}
    for finger in FINGERS:
        shares = [(v - start) / (end - start) if end != start else 0.0
                  for v, start, end in zip(values[finger], hand[finger]["open"], hand[finger]["closed"])]
        curl = sum(max(0.0, min(1.0, x)) for x in shares) / len(shares)
        curl = max(0.0, min(1.0, (curl - EDGE) / (1 - 2 * EDGE)))
        curls[finger] = curl ** THUMB_CURVE if finger == "thumb" else curl
    return curls


class Smoother:
    """Smooths a still hand strongly and a fast hand hardly at all ("One Euro" filter), so quick moves are not delayed."""

    def __init__(self):
        self.inner = dict.fromkeys(FINGERS, 0.0)
        self.speed = dict.fromkeys(FINGERS, 0.0)
        self.output = dict.fromkeys(FINGERS, 0.0)

    def update(self, curls, seconds):
        seconds = max(seconds, 0.001)

        def share(cutoff):
            return 1 - math.exp(-2 * math.pi * cutoff * seconds)

        for finger in FINGERS:
            change = curls[finger] - self.inner[finger]
            self.speed[finger] += share(2.0) * (change / seconds - self.speed[finger])
            self.inner[finger] += share(CALM + QUICK * abs(self.speed[finger])) * change
            value = self.inner[finger]
            if abs(value - self.output[finger]) > DEAD_ZONE:
                self.output[finger] = value
            elif curls[finger] in (0.0, 1.0) and abs(value - curls[finger]) < DEAD_ZONE:
                self.output[finger] = curls[finger]          # reach fully open and fully closed
        return dict(self.output)


# ------------------------------------------------------------------ the robot hand
def to_angles(curls, motors, limit=1.0):
    """Motor angles for the five fingers."""
    return [motors[f]["open"] + (motors[f]["closed"] - motors[f]["open"]) * min(curls[f], limit) for f in FINGERS]


def to_message(angles):
    pulses = [round(500 + max(0, min(180, a)) * 2000 / 180) for a in angles]
    return "M," + ",".join(map(str, pulses)) + "\n"


def find_port():
    from serial.tools import list_ports
    usb_chips = {0x10C4, 0x1A86, 0x0403, 0x303A}             # CP210x, CH340, FTDI, Espressif
    ports = [p for p in list_ports.comports() if p.vid in usb_chips]
    if len(ports) == 1:
        return ports[0].device
    if not ports:
        sys.exit("No ESP32 found. Plug it in with a USB data cable, or try --camera-only.")
    sys.exit("Several USB devices found: " + ", ".join(p.device for p in ports) + ". Choose one, e.g. --port COM5")


class Arm:
    """Keeps sending the wanted position. If this program stops, the ESP32 lets go of the motors by itself."""

    def __init__(self, link):
        self.link = link
        self.angles = None
        self.error = None
        self.running = True
        self.thread = threading.Thread(target=self._send, daemon=True)

    @classmethod
    def connect(cls, port=None):
        import serial
        name = port or find_port()
        try:
            link = serial.Serial(name, 115200, timeout=0.3, write_timeout=1)
        except serial.SerialException as problem:
            sys.exit(f"Cannot open {name}: {problem}\nClose the Arduino IDE's Serial Monitor and try again.")
        arm = cls(link)
        arm.check()
        print(f"Connected to the robot hand on {name}.")
        return arm

    def check(self, seconds=6):
        """The ESP32 restarts when the port opens, so keep asking until it answers."""
        end, answer = time.monotonic() + seconds, ""
        while time.monotonic() < end:
            self.link.write(b"?\n")
            answer = self.link.readline().decode("ascii", "ignore").strip()
            if answer == "HAND,1,OK":
                self.thread.start()
                return
        self.link.close()
        if answer.startswith("HAND"):
            sys.exit("The ESP32 answers but cannot find the servo board. Check SDA (27), SCL (26), VCC (3V3) and GND.")
        sys.exit("The ESP32 does not answer. Upload arm_firmware.ino to it first.")

    def move(self, angles):
        if self.error:
            sys.exit(f"Lost the connection to the ESP32: {self.error}")
        self.angles = angles

    def _send(self):
        while self.running:
            try:
                if self.angles:
                    self.link.write(to_message(self.angles).encode("ascii"))
                waiting = self.link.in_waiting
                if waiting:
                    self.link.read(waiting)
            except Exception as problem:                     # usually the USB cable was pulled out
                self.error = problem
                return
            time.sleep(0.03)

    def close(self, open_angles=None):
        """Open the hand, then switch the motors off."""
        if open_angles and self.angles and not self.error:
            self.angles = open_angles
            time.sleep(1.5)                                  # a fully closed hand needs about a second to open
        self.running = False
        if self.thread.is_alive():
            self.thread.join(1)
        try:
            self.link.write(b"OFF\n")
            self.link.flush()
            self.link.close()
        except Exception:
            pass


# ------------------------------------------------------------------ the simulated hand
def find_blender():
    found = shutil.which("blender")
    if found:
        return found
    versions = Path("C:/Program Files/Blender Foundation").glob("Blender */blender.exe")
    newest = max(versions, key=lambda p: [int(n) for n in p.parent.name.split()[1].split(".")], default=None)
    if not newest:
        sys.exit("Blender was not found. Install it from blender.org.")
    return str(newest)


def right_side_of_screen():
    """Blender's window option: leave room for the camera window on the left."""
    if sys.platform != "win32":
        return []
    import ctypes
    screen = ctypes.windll.user32.GetDC(0)
    width, height = (ctypes.windll.gdi32.GetDeviceCaps(screen, n) for n in (118, 117))     # real pixels
    ctypes.windll.user32.ReleaseDC(0, screen)
    left = int(width * 0.43)
    return ["--window-geometry", str(left), "60", str(width - left), str(height - 110)]


class VirtualArm:
    """Stands in for Arm: moves the 3D arm in Blender, no faster than the real motors would."""

    def __init__(self, motors):
        self.motors = motors
        self.target = None
        self.angles = [motors[f]["open"] for f in FINGERS]
        self.running = True
        self.link = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.link.bind(("127.0.0.1", 0))
        self.link.settimeout(0.5)
        self.folder = tempfile.TemporaryDirectory(prefix="robot_arm_", ignore_cleanup_errors=True)
        model = Path(shutil.copy(ARM_MODEL, self.folder.name))        # a copy, so your own file cannot be changed
        print("Opening the arm in Blender...")
        self.blender = subprocess.Popen(
            [find_blender(), *right_side_of_screen(), str(model), "--python", str(HERE / "live_arm.py"),
             "--", str(self.link.getsockname()[1])],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.address = self._wait_until_ready()
        self.thread = threading.Thread(target=self._send, daemon=True)
        self.thread.start()

    def _wait_until_ready(self, seconds=90):
        end = time.monotonic() + seconds
        while time.monotonic() < end and self.blender.poll() is None:
            try:
                return self.link.recvfrom(64)[1]
            except socket.timeout:
                pass
        if self.blender.poll() is None:
            self.blender.terminate()
        sys.exit("Blender did not start properly. Try again.")

    def move(self, angles):
        if self.blender.poll() is not None:
            sys.exit("The Blender window was closed.")
        self.target = angles

    def _send(self):
        before = time.monotonic()
        while self.running:
            time.sleep(0.016)
            now = time.monotonic()
            step, before = MOTOR_SPEED * (now - before), now
            if not self.target:
                continue
            self.angles = [a + max(-step, min(step, t - a)) for a, t in zip(self.angles, self.target)]
            shares = {}
            for finger, angle in zip(FINGERS, self.angles):
                start, end = self.motors[finger]["open"], self.motors[finger]["closed"]
                shares[finger] = round((angle - start) / (end - start), 4) if end != start else 0.0
            self.link.sendto(json.dumps(shares).encode("ascii"), self.address)

    def close(self, open_angles=None):
        self.running = False
        self.thread.join(1)
        if self.blender.poll() is None:
            self.link.sendto(b'{"quit": true}', self.address)
            try:
                self.blender.wait(5)
            except subprocess.TimeoutExpired:
                self.blender.terminate()
                self.blender.wait(5)
        self.link.close()
        self.folder.cleanup()


# ------------------------------------------------------------------ camera and tracking
def get_model():
    if not MODEL_FILE.exists():
        print("Downloading Google's hand tracking model (8 MB, only this once)...")
        try:
            with urllib.request.urlopen(MODEL_URL, timeout=60) as reply:
                data = reply.read()
        except OSError as problem:
            sys.exit(f"The download failed: {problem}\nCheck the internet connection and try again.")
        if base64.b64encode(hashlib.md5(data).digest()).decode() != MODEL_MD5:
            sys.exit("The downloaded model is damaged or has changed. Nothing was saved; try again.")
        MODEL_FILE.write_bytes(data)
    return MODEL_FILE.read_bytes()


class Tracker:
    def __init__(self):
        import mediapipe as mp
        from mediapipe.tasks.python import vision
        self.mp = mp
        self.connections = vision.HandLandmarksConnections.HAND_CONNECTIONS
        self.model = vision.HandLandmarker.create_from_options(vision.HandLandmarkerOptions(
            base_options=mp.tasks.BaseOptions(model_asset_buffer=get_model()),
            running_mode=vision.RunningMode.VIDEO, num_hands=1,
            min_hand_detection_confidence=0.6, min_hand_presence_confidence=0.6, min_tracking_confidence=0.6))
        self.last = 0

    def find(self, rgb):
        """Returns (picture points, 3D points), or None when no hand is visible."""
        self.last = max(self.last + 1, int(time.monotonic() * 1000))
        image = self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=rgb)
        result = self.model.detect_for_video(image, self.last)
        if not result.hand_landmarks:
            return None
        return result.hand_landmarks[0], result.hand_world_landmarks[0]

    def close(self):
        self.model.close()


class Camera:
    """Keeps only the newest picture. Without this, old pictures queue up and the robot lags behind your hand."""

    def __init__(self, source):
        self.source = source
        self.picture = None
        self.running = True
        self.news = threading.Condition()
        self.thread = threading.Thread(target=self._watch, daemon=True)
        self.thread.start()

    def _watch(self):
        while self.running:
            ok, picture = self.source.read()
            with self.news:
                self.picture = picture if ok else None
                self.running = self.running and ok
                self.news.notify()

    def read(self):
        with self.news:
            self.news.wait_for(lambda: self.picture is not None or not self.running, timeout=5)
            picture, self.picture = self.picture, None
        return picture is not None, picture

    def release(self):
        self.running = False
        self.thread.join(2)
        self.source.release()


def open_camera(number):
    import cv2
    source = cv2.VideoCapture(number, cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_ANY)
    if not source.isOpened():
        sys.exit("Cannot open the webcam. Close other apps that use it, or try --camera 1.")
    source.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    source.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    return Camera(source)


def show_window(beside_blender):
    import cv2
    cv2.namedWindow(WINDOW)
    if beside_blender:                                       # top left, in front of other windows
        cv2.moveWindow(WINDOW, 0, 0)
        cv2.setWindowProperty(WINDOW, cv2.WND_PROP_TOPMOST, 1)


def draw(frame, found, connections, curls, status, note):
    import cv2
    height, width = frame.shape[:2]
    if found:
        spots = [(int(p.x * width), int(p.y * height)) for p in found[0]]
        for c in connections:
            cv2.line(frame, spots[c.start], spots[c.end], (120, 220, 120), 2, cv2.LINE_AA)
        for spot in spots:
            cv2.circle(frame, spot, 4, (60, 120, 255), -1, cv2.LINE_AA)
    cv2.rectangle(frame, (0, 0), (190, 158), (30, 30, 30), -1)
    cv2.putText(frame, status, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    for i, finger in enumerate(FINGERS):
        y = 48 + 24 * i
        cv2.putText(frame, finger, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1, cv2.LINE_AA)
        cv2.rectangle(frame, (75, y - 11), (178, y + 2), (90, 90, 90), 1)
        cv2.rectangle(frame, (77, y - 9), (77 + int(99 * curls[finger]), y), (80, 200, 80), -1)
    text = note or "1 learn my hand   Space pause   Esc quit"
    cv2.rectangle(frame, (0, height - 30), (width, height), (30, 30, 30), -1)
    cv2.putText(frame, text, (10, height - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)


class Lesson:
    """Learns your own hand: three poses, each with three seconds to get ready and one second of measuring."""
    POSES = (("open", "OPEN hand, thumb out to the side"), ("fist", "Make a FIST"),
             ("across", "Fingers STRAIGHT, thumb ACROSS the palm"))
    READY, MEASURE = 3.0, 1.0

    def __init__(self, now):
        self.start = self.last = now
        self.seen = {name: [] for name, _ in self.POSES}

    def update(self, values, now):
        """Returns the text to show, or None when all poses are done. The clock stops while no hand is visible."""
        if not values:
            self.start += now - self.last
        self.last = now
        step, passed = divmod(now - self.start, self.READY + self.MEASURE)
        if step >= len(self.POSES):
            return None
        name, text = self.POSES[int(step)]
        if not values:
            return f"{int(step) + 1}/3  {text}   (I cannot see your hand)"
        if passed < self.READY:
            return f"{int(step) + 1}/3  {text}   {math.ceil(self.READY - passed)}"
        self.seen[name].append(values)
        return f"{int(step) + 1}/3  {text}   HOLD STILL"

    def finish(self, settings):
        """Save what was learned. Returns a message; nothing is saved if a pose was not clear."""
        for name, text in self.POSES:
            if len(self.seen[name]) < 5:
                return f"Not saved: I could not see this pose: {text}"

        def middle(pose, finger):
            return [round(statistics.median(v[finger][i] for v in self.seen[pose]), 3) for i in (0, 1)]

        learned = {f: {"open": middle("open", f), "closed": middle("across" if f == "thumb" else "fist", f)} for f in FINGERS}
        for finger, pose in learned.items():
            (a, b), (c, d) = pose["open"], pose["closed"]
            clear = (a - c > 0.4 and b - d > 15) if finger == "thumb" else (c - a > 60 and b - d > 0.25)
            if not clear:
                return f"Not saved: the {finger} looked the same open and closed. Press 1 to try again"
        settings["hand"] = learned
        save_settings(settings)
        return "Saved. The robot now knows your hand"


def mirror_hand(settings, arm, tracker, camera, limit):
    import cv2
    smoother, curls = Smoother(), dict.fromkeys(FINGERS, 0.0)
    open_hand = dict.fromkeys(FINGERS, 0.0)
    before = seen = time.monotonic()
    paused, lesson, rate = False, None, 30.0
    note, note_until = ("", 0.0) if SETTINGS_FILE.exists() and settings["hand"] != DEFAULTS["hand"] else \
                       ("Press 1 first: it learns your hand in 12 seconds", before + 60)
    while True:
        ok, frame = camera.read()
        if not ok:
            print("The webcam stopped sending pictures.")
            return
        frame = cv2.flip(frame, 1)
        found = tracker.find(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        now = time.monotonic()
        values = measure(found, frame.shape[1], frame.shape[0]) if found else None
        if found:
            seen = now
        if lesson:
            text = lesson.update(values, now)
            if text:
                note, note_until = text, now + 1
            else:
                note, note_until, lesson = lesson.finish(settings), now + 5, None
        if paused or lesson or now - seen > LOST_HAND:
            curls = smoother.update(open_hand, now - before)
        elif found:
            curls = smoother.update(to_curls(values, settings["hand"]), now - before)
        rate += 0.05 * (1 / max(now - before, 0.001) - rate)
        before = now
        if arm:
            arm.move(to_angles(curls, settings["motors"], limit))

        status = "LEARNING" if lesson else "PAUSED" if paused else "Following" if found else "No hand visible"
        draw(frame, found, tracker.connections, curls, f"{status}  {rate:.0f}/s", note if now < note_until else "")
        cv2.imshow(WINDOW, frame)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            return
        if key == ord(" "):
            paused, lesson = not (paused or lesson), None    # also stops a lesson
        elif key == ord("1"):
            lesson, paused = Lesson(now), False


# ------------------------------------------------------------------ setting up the motors
def set_up_motors(settings, arm):
    motors = settings["motors"]
    print("\nThe finger lines must be OFF for this. Each motor makes one short turn.")
    print("Look straight at the end of the motor's shaft.\n")
    rest = [90.0] * 5
    for number, finger in enumerate(FINGERS):
        while True:
            start = list(rest)
            start[number] = 75.0
            arm.move(start)
            input(f"Output {number}, {finger}: press Enter and watch it turn... ")
            end = list(rest)
            end[number] = 105.0
            arm.move(end)
            time.sleep(0.6)
            answer = input("  Which way? a = anticlockwise, c = clockwise, n = did not move, r = repeat: ").strip().lower()
            if answer in ("a", "c"):
                m = motors[finger]
                low, high = sorted((m["open"], m["closed"]))
                m["open"], m["closed"] = (low, high) if answer == "a" else (high, low)
                break
            if answer == "n":
                print(f"  Check its plug: output {number}, brown wire to GND, and the 6 V supply switched on.")
                break
        rest[number] = float(motors[finger]["open"])
        arm.move(list(rest))
    save_settings(settings)
    arm.move(to_angles(dict.fromkeys(FINGERS, 0.0), motors))
    print("\nSaved. All motors now hold the OPEN position.")
    print("Fit the pulleys now. To tie the finger lines later, run --sliders: it holds this same position.")
    input("Press Enter to switch the motors off... ")


def use_sliders(settings, arm, limit):
    import cv2
    import numpy
    for finger in FINGERS:
        cv2.createTrackbar(finger, WINDOW, 0, 100, lambda _: None)
    picture = numpy.full((60, 480, 3), 40, numpy.uint8)
    cv2.putText(picture, "Drag to close a finger.  Esc = quit", (12, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    while True:
        cv2.imshow(WINDOW, picture)
        key = cv2.waitKey(30) & 0xFF
        if key in (ord("q"), 27) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            return
        curls = {f: cv2.getTrackbarPos(f, WINDOW) / 100 for f in FINGERS}
        arm.move(to_angles(curls, settings["motors"], limit))


# ------------------------------------------------------------------ start
def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--camera-only", action="store_true", help="try the hand tracking without the robot")
    mode.add_argument("--setup", action="store_true", help="check which way each motor turns")
    mode.add_argument("--sliders", action="store_true", help="move the fingers with the mouse")
    parser.add_argument("--simulate", action="store_true", help="move the 3D arm in Blender instead of the real one")
    parser.add_argument("--limit", type=int, default=100, metavar="PERCENT", help="how far the fingers may close, 1 to 100")
    parser.add_argument("--port", help="the ESP32's port, for example COM5 (normally found by itself)")
    parser.add_argument("--camera", type=int, default=0, help="webcam number, normally 0")
    args = parser.parse_args()
    if not 1 <= args.limit <= 100:
        parser.error("--limit must be between 1 and 100")
    if args.simulate and (args.setup or args.camera_only):
        parser.error("--simulate works alone or with --sliders")

    settings = load_settings()
    limit = args.limit / 100
    arm = tracker = camera = None
    try:
        if args.simulate:
            arm = VirtualArm(settings["motors"])
        elif not args.camera_only:
            arm = Arm.connect(args.port)
        if args.setup:
            set_up_motors(settings, arm)
        elif args.sliders:
            show_window(args.simulate)
            use_sliders(settings, arm, limit)
        else:
            tracker, camera = Tracker(), open_camera(args.camera)
            show_window(args.simulate)
            mirror_hand(settings, arm, tracker, camera, limit)
    except KeyboardInterrupt:
        pass
    finally:
        if arm:
            arm.close(to_angles(dict.fromkeys(FINGERS, 0.0), settings["motors"]))
        if camera:
            camera.release()
        if tracker:
            tracker.close()
        if not args.setup:
            import cv2
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
