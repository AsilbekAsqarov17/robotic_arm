# Robotic hand + forearm: parts and electronics

Tags: **seen** = visible in the reels, **inferred** = deduced from them, **mine** = my design choice.

## How it works

A webcam sees your hand, MediaPipe (Python) finds 21 landmarks and computes finger angles, and the
PC sends servo angles over USB to an Arduino. Each finger has one servo in the forearm that winds a
braided line on a pulley. The line runs through the palm to the fingertip and curls the finger. An
elastic cord on the back of the finger opens it again.

## Motors (7)

| Qty | Motor | Job | Arduino pin | Basis |
|---|---|---|---|---|
| 1 | MG995 / MG996R | Thumb curl | D8 | seen |
| 1 | MG995 / MG996R | Index curl | D9 | seen |
| 1 | MG995 / MG996R | Middle curl | D10 | seen |
| 1 | MG995 / MG996R | Ring curl | D11 | seen |
| 1 | MG995 / MG996R | Pinky curl | D12 | seen |
| 1 | SG90 9 g | Swings the thumb base | D13 | seen |
| 1 | MG995 / MG996R | Wrist rotation | D3 | pin seen in code; motor type and position in the base are mine |

The pin map is readable in the second reel's code. The thumb/index/... to servo-bay position mapping is mine.

## Electronics

| Qty | Part | Basis |
|---|---|---|
| 1 | Arduino running StandardFirmata (modelled as an Uno) | seen in code (`pyfirmata2`); the exact board is never shown |
| 1 | Servo power board: 7 three-pin headers, screw terminal, fuse, 1000 uF capacitor | mine; the reel uses a breadboard |
| 1 | 6 V supply, 10 A or more | reel uses a bench supply; rating is mine |
| 1 | USB webcam + PC | seen |
| 1 | USB cable, DC jack, servo extension leads | inferred |

- **Custom PCB: none in the reels.** The power board here can be perfboard. It could become your own PCB later.
- **Never power these servos from the Arduino's 5 V pin.** One MG996R can draw about 2.5 A when stalled at 6 V.
  Six stalled together is about 15 A, so fuse the supply and avoid stalling them all.
- Connect the servo supply ground to Arduino GND, or the signals will not work.
- Breadboards are not rated for these currents.

## Mechanical hardware

| Qty | Part |
|---|---|
| 24 | M3 x 10 screws, servo tabs (6 large servos x 4) |
| 2 | M3 x 12 screws, servo frame to forearm shell |
| 6 | M3 x 8 pan-head screws: 3 palm to forearm, 3 forearm cup to shell |
| 4 | M3 x 10 pan-head screws, base lid |
| 10 | M2 screws, pulley to servo horn |
| 2 | Small screws with washers, cup floor to wrist servo horn (3.2 mm holes, 28 mm apart; not modelled, match your horn) |
| 14 | 2 mm steel pins, finger joints (14 joints) |
| 2 m | Braided fishing line, about 0.5 mm |
| 2 m | 1 mm elastic cord |
| 6 | 25T servo horns (5 pulleys, 1 wrist) |
| 1 | 3 mm acrylic sheet, 168 x 104 mm, base lid |

### Screw joints

- **Palm to forearm:** three tabs on the forearm shell slide up into the wrist collar (0.3 mm gap). One M3 x 8 goes in
  from each side and one from the back. The collar has 3.4 mm clearance holes; the tabs have 2.5 mm holes that the screws tap.
- **Forearm cup to shell:** three tabs on the cup rise 14 mm inside the shell (0.3 mm gap). One M3 x 8 goes in from each
  side and one from the back, 8 mm above the seam. Same hole sizes as the palm joint.
- **Base lid:** four M3 x 10 screws into corner posts in the base box (2.5 mm holes, 12 mm deep).
- **Cutting the lid** (measured from the centre of the sheet, front edge = -Y): four 3.4 mm holes at X +/-76, Y +/-44;
  one opening X +/-10.3, Y -31 to +10.6 for the servo; joined to it, a wire slot X +/-6, Y up to +21.

### Assembly order

1. Fit the electronics and wrist servo in the base, screw on the lid, and glue the turntable ring to it, centred on the servo shaft.
2. Fit the horn to the wrist servo, then screw the forearm cup to the horn from inside. You cannot reach these screws later.
3. Screw the servos and pulleys to the servo frame, and the frame to the forearm shell.
4. Feed the servo leads through the hole in the cup floor, lower the loaded shell into the cup, and fit its three screws.
5. Thread the finger lines through the palm, slide the palm over its tabs, and fit its three screws.

## Printed parts (26 STLs in `stl/`)

15 finger/thumb parts (14 phalanges + thumb base), palm with wrist collar, forearm cup, forearm shell,
servo frame, 5 pulleys, base box, turntable ring. About 537 cm3 of solid volume, so at most about 670 g of PLA.

## Key numbers

- Height about 455 mm on its base; forearm 205 mm long, 91 mm at its widest.
- Each finger joint bends 75 degrees. A full curl needs about 31 mm of line; the 11 mm pulley gives 34.6 mm in 180 degrees.
- Dimensions were scaled from the MG995 case (40.7 x 19.7 x 42.9 mm) as seen in the video, so they are estimates.

## Before you print

- This is a CAD model that has not been test-printed. Print one finger, one pulley and the servo frame first.
- Measure your servos: MG995 and SG90 clones vary. Tab-hole spacing and SG90 sizes are nominal values I did not source.
- Pulleys have a plain bore and two screw holes to bolt onto a horn; adjust the hole spacing to your horn.
- The turntable ring is glued, not screwed (see assembly order).
- Use a two-arm servo horn on the wrist servo. A large round one would cover the hole the wires pass through.
- Wires twist as the wrist turns. Leave slack in the base; wire clearance was checked only with the wrist centred.
- Limit thumb curl to about 0.55 when the thumb is swung in, or it hits the SG90.

## Original design

Both reels appear to be based on "Humanoid Robotic Hand" by grossrc (2017), whose page is shown in the second reel:
https://www.myminifactory.com/object/3d-print-humanoid-robotic-hand-34508
This model is drawn from scratch and does not use those files.
