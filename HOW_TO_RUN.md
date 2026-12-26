# How to run the robot hand

**You do not train anything.** The program uses MediaPipe, Google's hand tracking, which is already trained.

There are two programs, both in the `code` folder (`live_arm.py` is a helper for Blender that starts by itself):

| Program | Runs on | Opened with | Job |
|---|---|---|---|
| `arm_firmware/arm_firmware.ino` | ESP32 | Arduino IDE | Moves the 5 motors |
| `hand_control.py` | Your PC | Terminal (PowerShell or VS Code) | Watches your hand through the webcam |

This PC already has the Arduino IDE with ESP32 support, Python 3.13 and the Python packages. On another PC, install those and
run `python -m pip install mediapipe opencv-python pyserial`.

## 1. Try the hand tracking now (no robot needed)

Open a terminal in the `code` folder and run:

```powershell
python hand_control.py --camera-only
```

The first time, it downloads Google's 8 MB hand model. Your webcam picture opens with lines drawn on your hand and a bar for
each finger. The program does not save or send the video.

- Press **1** first. The program learns your hand in three poses, about 12 seconds: open hand with the thumb out to the side,
  a fist, then straight fingers with the thumb across the palm. The text at the bottom tells you when to change.
- Face your palm to the camera, with your whole hand and wrist in the picture and good light. The number next to "Following" is
  pictures per second. Below about 20 the robot reacts late, usually because the room is dark.
- **Space** pauses, **Esc** quits.

## 1b. Watch the 3D arm copy your hand (no robot needed)

```powershell
python hand_control.py --simulate
```

Blender opens with the arm on the right, and your webcam picture opens on the left. The arm moves at the speed the real motors are
set to.

- Click the webcam window before you use **1**, **Space** or **Esc**. Esc closes both windows.
- In Blender, hold the middle mouse button to look around the arm and scroll to zoom.
- `python hand_control.py --simulate --sliders` moves the 3D arm with the mouse instead of the webcam.
- It uses a copy of `robot_arm.blend`, so your file is not changed.

## 2. Put the program on the ESP32 (once)

1. Open `code/arm_firmware/arm_firmware.ino` in the Arduino IDE.
2. Plug in the ESP32 with a USB **data** cable.
3. Choose the board **ESP32 Dev Module** and its COM port, then click **Upload**. If it hangs at "Connecting...", hold the
   ESP32's BOOT button until the upload starts.
4. Close the Serial Monitor if it is open. Only one program can use the port at a time.

If no COM port appears, try another cable first. Then install the USB driver for your board's chip (CP210x or CH340).

## 3. Check the motors, before any finger line is tied

Wire everything as in `PARTS.md`, switch on the 6 V supply, and run:

```powershell
python hand_control.py --setup
```

Each motor makes one short turn and the program asks which way it went. If a motor is reversed, it corrects that by itself.
At the end the motors hold the open position: fit the pulleys and the thumb motor's
plastic arm then (`PARTS.md`, assembly order).

## 4. Tie the finger lines

```powershell
python hand_control.py --sliders
```

With every slider at 0 the motors hold the hand open. Tie each line just tight, then move the sliders slowly to test each finger.
If a motor hums or a finger jams, move the slider back at once.

## 5. Control it with your hand

Start gently, closing only 30 % of the way:

```powershell
python hand_control.py --limit 30
```

If that looks good, go to 60, then run it without a limit:

```powershell
python hand_control.py
```

## Good to know

- All five fingers move independently. The thumb has one motor: it bends up and
  inwards while its base turns 45 degrees. It does not reach across to the pinky.
- If your hand leaves the picture, the robot hand opens after a second. If the program stops, the ESP32 lets go of the motors
  after 2 seconds.
- Your settings are saved in `code/hand_settings.json`. To close a finger less, move its `closed` motor angle closer to `open`.
- Never power the servos from the ESP32. Use the separate 6 V supply, with its minus joined to the ESP32's GND.

## If something goes wrong

| Message or problem | Do this |
|---|---|
| No ESP32 found | Use a USB data cable, or name the port: `--port COM5` |
| Cannot open COM... | Close the Arduino Serial Monitor |
| Cannot find the servo board | Check SDA (27), SCL (26), VCC (3V3) and GND |
| Cannot open the webcam | Close other camera apps, or add `--camera 1` |
| ESP32 restarts when the fingers move | The 6 V supply is too weak, or the grounds are not joined |

The idea and wiring follow https://github.com/aykhanium/Robotic-Hand. The code here is newly written, so the two projects' PC and
ESP32 programs cannot be mixed.
