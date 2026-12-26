# Robotic hand + forearm: parts and electronics (5 servos)

The electronics match the first reel author's repo, https://github.com/aykhanium/Robotic-Hand. The 3D model and the programs in
`code/` are my own. To run the hand, see `HOW_TO_RUN.md`. The earlier 7-servo version is in
`old_7_servo_version/`; do not print its palm or thumb base, because the finger-line holes in them are blocked (fixed here).

Tags: **repo** = from the author's repo, **reel** = seen in the videos, **mine** = my design choice.

## How it works

A webcam sees your hand, MediaPipe (Python) works out how far each finger is bent, and the PC sends that over USB to an
ESP32. The ESP32 tells the PCA9685 board where to turn each servo. Each big servo winds a line on a pulley, which curls a
finger. Elastic cord on the back of the finger opens it again.

## Motors (5)

| PCA9685 output | Motor | Job |
|---|---|---|
| 0 | SG90 9 g, in the palm | Turns the thumb's base 45 degrees and bends the thumb |
| 1 | MG995 / MG996R | Index finger |
| 2 | MG995 / MG996R | Middle finger |
| 3 | MG995 / MG996R | Ring finger |
| 4 | MG995 / MG996R | Pinky finger |

The outputs are from the repo. It does not name the big servos; MG995 is from the second reel. Buy the 180-degree version.

**Every finger has its own motor.** In the author's version the thumb line shares the pinky's motor, so those two always move
together. Here the SG90 moves the thumb alone, along the path measured in the first reel:

- The base turns 45 degrees: from 15 degrees behind the palm's plane (open) to 30 degrees in front of it (closed).
- At the same time the first joint bends 45 degrees and the second 85, so the tip goes up and inwards at an angle.

The SG90 turns the base directly. The thumb's line is knotted on the palm and runs around a groove at the back of the base, so the
turn winds in the 11 mm of line that bends the thumb. In the reel the base turns first and the bend follows; here they happen
together, because one motor does both. A human thumb's base moves about 53 degrees along the palm and 42 degrees away from it, so
45 degrees is realistic and a 90-degree swing is not.

The angles are read from video frames. Expect errors of about 5 to 10 degrees.

## Electronics

| Qty | Part | Basis |
|---|---|---|
| 1 | ESP32 dev board (modelled as 38-pin, 55 x 28 mm) | repo; exact board not named |
| 1 | PCA9685 16-channel servo driver | repo |
| 1 | 6 V supply, 5 A | mine; the repo suggests about 2 A, but one stalled MG996R alone can draw about 2.5 A |
| 1 | 1000 uF capacitor on the PCA9685 | mine |
| 1 | DC jack rated for 5 A | mine |
| 1 | Webcam, PC, USB data cable | repo |

### Wiring

| From | To |
|---|---|
| ESP32 GPIO 27 | PCA9685 SDA |
| ESP32 GPIO 26 | PCA9685 SCL |
| ESP32 3V3 | PCA9685 VCC (powers the chip; the repo's guide leaves this one out) |
| ESP32 GND | PCA9685 GND |
| 6 V supply + | PCA9685 V+ (servo power only, never to the ESP32 3V3 pin) |
| 6 V supply - | PCA9685 GND |

No custom PCB is needed.

## Mechanical hardware

| Qty | Part |
|---|---|
| 16 | M3 x 10 screws, servo tabs (4 large servos x 4) |
| 2 | M3 x 12 screws, servo frame to forearm shell |
| 6 | M3 x 8 pan-head screws: 3 palm to forearm, 3 forearm cup to shell |
| 4 | M3 x 10 pan-head screws, base lid |
| 3 | M3 x 20 screws and nuts, forearm cup to base lid |
| 8 | M2 screws, pulley to servo horn |
| 1 | M3 x 10 screw, thumb pivot, put in from inside the wrist |
| 1 | SG90 single-arm horn (comes with the servo), arm cut to 10 mm |
| 4 | M2.5 screws, PCA9685 board |
| 2 | Small zip ties, ESP32 to its stand |
| 14 | 2 mm steel pins, finger joints |
| 2 m | Braided fishing line, about 0.5 mm |
| 2 m | 1 mm elastic cord |
| 4 | 25T servo horns |
| 1 | 3 mm acrylic sheet, 168 x 104 mm, base lid |

### Screw joints

- **Palm to forearm:** three tabs on the forearm shell slide up into the wrist collar (0.3 mm gap). One M3 x 8 goes in
  from each side and one from the back. The collar has 3.4 mm clearance holes; the tabs have 2.5 mm holes that the screws tap.
- **Forearm cup to shell:** three tabs on the cup rise 14 mm inside the shell. One M3 x 8 from each side and one from the back.
- **Arm to base:** three M3 x 20 screws go down through the cup floor, mounting ring and lid, with nuts under the lid.
- **Base lid:** four M3 x 10 screws into corner posts in the base box (2.5 mm holes, 12 mm deep).
- **Cutting the lid** (measured from the centre of the sheet, front edge = -Y): one 20 mm hole in the centre; four 3.4 mm
  holes at X +/-76, Y +/-44; three 3.4 mm holes at (14.7, 8.5), (-14.7, 8.5) and (0, -17).

### Assembly order

1. Bolt the forearm cup, mounting ring and lid together with the three M3 x 20 screws and nuts. You cannot reach these later.
2. Screw the PCA9685 into the base and zip-tie the ESP32 to its stand, USB facing the front opening.
3. Screw the servos and pulleys to the servo frame, and the frame to the forearm shell. Seen from
   the front (palm side): upper front = index, shaft right; upper rear = pinky, shaft left; lower front = ring, shaft left;
   lower rear = middle, shaft right. Keep this order, or two fingers will wind backwards.
4. Feed the servo leads down through the cup floor, lower the loaded shell into the cup, and fit its three screws.
5. Plug the leads into outputs 0 to 4, then screw down the lid. The whole arm lifts off with the lid if you need to get back in.
6. Fit the thumb. Build it as one unit first:
   - Lead the thumb's line from the tip through both segments and the thumb base, and out into the groove. Knot it at the tip.
   - Knot the two elastic ends where they come out at the back of the thumb.
   - Turn the SG90 to its open position (65 degrees), then fix its plastic arm in the slot on top of the thumb base, pointing to the back.
   - Turn the thumb 60 degrees forward, thread the line through the small hole beside the notch, and slide the unit into the palm from
     the front. Then turn the thumb back to open and put in the M3 x 10 pivot screw from inside the wrist.
   - Pull the line just tight with the thumb open and straight, and knot it on the palm face.
   Then thread the lines through the palm, slide the palm over its tabs, and fit its three screws.
7. Tie the lines while the motors hold the open position (`HOW_TO_RUN.md`, step 4). The thumb's line is already tied.

## Printed parts (25 STLs in `stl/`)

15 finger/thumb parts (14 phalanges + thumb base), palm with wrist collar, forearm cup, forearm shell,
servo frame, 4 pulleys, base box, mounting ring. About 544 cm3 of solid volume, so at most about 680 g of PLA.

## Key numbers

- Height about 455 mm on its base; forearm 205 mm long, 91 mm at its widest.
- Each finger joint bends 75 degrees. A full curl needs about 25.7 mm of line, but the pulley winds 30.7 mm over 160
  degrees. Until the pulleys are made smaller, set each finger's `closed` motor angle about 25 degrees nearer to `open`.
- Dimensions were scaled from the MG995 case (40.7 x 19.7 x 42.9 mm) as seen in the video, so they are estimates.

## Before you print

- This is a CAD model that has not been test-printed. Print one finger, one pulley and the servo frame first.
- Measure your parts: MG995 and SG90 clones vary, and so do ESP32 and PCA9685 boards. Their hole positions here are nominal.
- Pulleys have a plain bore and two screw holes 14 mm apart to bolt onto a horn; adjust them to your horn.
- The thumb is the least proven part. Print the thumb base and the palm first and check that the servo arm
  fits its slot, the line runs smoothly in the groove, and the thumb base turns freely. SG90 horns differ slightly.
- The wrist does not rotate. The author's version has no wrist motor either.

## Original design

Both reels appear to be based on "Humanoid Robotic Hand" by grossrc (2017), whose page is shown in the second reel:
https://www.myminifactory.com/object/3d-print-humanoid-robotic-hand-34508
This model is drawn from scratch and does not use those files.
