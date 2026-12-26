# Robotic arm

A 3D-printable robotic hand and forearm that copies your hand through a webcam. It uses five servos, an ESP32 and a PCA9685 servo
board. You can also try it without any hardware: a 3D model in Blender follows your hand live.

| Open | Fist |
|---|---|
| ![The arm with an open hand](renders/front_open.png) | ![The arm making a fist](renders/front_fist.png) |

Videos: [full movement](renders/motion.mp4), [thumb close-up](renders/thumb_motion.mp4)

> **Status: work in progress.** The model has only been checked on the computer. Nothing has been printed or built yet, and the
> print files will still change. Please wait before printing; see [What is left to do](#what-is-left-to-do).

## How it works

```
webcam -> MediaPipe hand tracking (Python, PC) -> USB -> ESP32 -> PCA9685 -> 5 servos -> lines pull the fingers
```

- Each finger has its own motor and is pulled closed by a line. Elastic cord opens it again.
- The thumb has one small motor. Its base turns 45 degrees while the thumb bends up and inwards.
- MediaPipe is already trained, so there is nothing to train. The program only learns the size of your hand, in about 12 seconds.

## Try it without hardware

You need a webcam, [Python](https://www.python.org/) and [Blender](https://www.blender.org/) (made with 4.3). It was made and
tested on Windows 11 with Python 3.13.

```powershell
python -m pip install mediapipe opencv-python pyserial
cd code
python hand_control.py --simulate
```

Blender opens with the arm, next to your webcam picture. Click the webcam window, press **1** and copy the three poses it asks for.
**Space** pauses and **Esc** quits. The video is not saved or sent anywhere.

| Command | What it does |
|---|---|
| `python hand_control.py --camera-only` | Shows only the hand tracking |
| `python hand_control.py --simulate` | Your hand moves the 3D arm |
| `python hand_control.py --simulate --sliders` | The mouse moves the 3D arm |
| `python hand_control.py --setup` | Checks the real motors one by one |
| `python hand_control.py --limit 30` | Moves the real hand, closing only 30 % |
| `python hand_control.py` | Moves the real hand |

The full guide, with ESP32 upload and troubleshooting, is in [HOW_TO_RUN.md](HOW_TO_RUN.md).

## Main parts

| Qty | Part |
|---|---|
| 4 | MG995 or MG996R servo, 180-degree version (fingers) |
| 1 | SG90 servo (thumb) |
| 1 | ESP32 dev board |
| 1 | PCA9685 16-channel servo board |
| 1 | 6 V, 5 A power supply |
| 25 | 3D-printed parts, roughly 375 g of PLA at 20 % fill, without supports |

Never power the servos from the ESP32. Wiring, screws and assembly steps are in [PARTS.md](PARTS.md).

| Motors in the forearm | Electronics in the base |
|---|---|
| ![Servos and pulleys in the forearm](renders/servo_bay.png) | ![ESP32 and servo board in the base box](renders/electronics.png) |

## Files

| Path | What it is |
|---|---|
| `robot_arm.blend` | The 3D model, with moving joints |
| `stl/` | The 25 print files |
| `code/hand_control.py` | PC program: webcam tracking and motor control |
| `code/live_arm.py` | Helper that moves the arm in Blender |
| `code/arm_firmware/` | ESP32 program (Arduino IDE) |
| `build_arm.py` | Builds the model and the print files from the sizes at the top of the script |
| `check_model.py` | Checks for parts that touch, screws that miss and blocked lines |
| `render_views.py` | Makes the pictures in `renders/` |
| `old_7_servo_version/` | The first version, kept for reference. Do not print it |

To rebuild and check the model:

```powershell
blender -b -P build_arm.py
blender -b robot_arm.blend -P check_model.py
```

If Windows does not know the command `blender`, use the full path to `blender.exe`.

## What is left to do

- [ ] Make the finger pulleys smaller. They wind about 31 mm of line, but a finger needs only about 26 mm.
- [ ] Correct the slot for the SG90's mounting ears, which may be about 1 mm off.
- [ ] Give the thumb a rounded, moving pad (thenar), like a human hand.
- [ ] Test-print the parts and try it with real motors.

## Credits

The idea and the electronics follow [aykhanium's Robotic-Hand](https://github.com/aykhanium/Robotic-Hand) and the
[Instagram reel](https://www.instagram.com/reel/DecZ027OuMB/) about it. Some design choices come from
[another reel](https://www.instagram.com/reel/DZhK9qoKVhr/) by pathofseb. The 3D model and the code here were made from scratch, so
the programs of the two projects cannot be mixed. Hand tracking is by Google's
[MediaPipe](https://ai.google.dev/edge/mediapipe/solutions/vision/hand_landmarker).
