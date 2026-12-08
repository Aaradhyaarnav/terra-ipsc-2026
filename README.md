# Terra

Terra is a small ESP32 robot we built for **Terra Incognita**, the robotics event at IPSC IT Fest 2026 (The Doon School, Dehradun, 8 to 10 Dec).

The job: put the robot in an arena it has never seen, let it find its own way around, and come back with a map. No remote, no help once START is pressed.

Terra does it by hugging the right hand wall, the same trick you'd use to get out of a hedge maze. While it drives, it keeps track of where it is and marks every wall its lasers hit on a 30 x 30 grid. When it gets back to where it started, it stops on its own and the map is ready.

**The code in `terra/terra.ino` is version 26e, the exact file that was on the robot for our arena run on 8 Dec.**

## Contents

1. [Sensor list](#sensor-list)
2. [SLAM method](#slam-method)
3. [Start steps](#start-steps)
4. [Where each part is in the source code](#where-each-part-is-in-the-source-code)
5. [No stored map](#no-stored-map)
6. [How it drives](#how-it-drives)
7. [Our arena run on 8 Dec](#our-arena-run-on-8-dec)
8. [Things that went wrong in testing](#things-that-went-wrong-in-testing)

## Sensor list

| Sensor | How many | What it measures | Used for |
|---|---|---|---|
| VL53L0X laser distance sensor, FRONT (mux ch 0) | 1 | distance straight ahead | turning at walls, mapping |
| VL53L0X, FRONT LEFT 45° (mux ch 1) | 1 | distance at 45° left | mapping, backup for the front sensor |
| VL53L0X, FRONT RIGHT 45° (mux ch 2) | 1 | distance at 45° right | corner bump check, mapping |
| VL53L0X, RIGHT FRONT "R1" (mux ch 5) | 1 | distance to the right wall | wall following, mapping, heading fix |
| VL53L0X, RIGHT BACK "R2" (mux ch 6) | 1 | distance to the right wall | wall following (angle to wall), heading fix |
| MPU6050 gyro (Z axis only, own I2C bus) | 1 | turn rate (°/s) | heading for localisation, measuring turns |
| N20 motor encoder (right wheel, ESP32 hardware pulse counter) | 1 | distance driven (0.0992 mm per count) | position for localisation |

All are single-point sensors (no LIDAR, no camera).

Other parts:

| Part | What it does |
|---|---|
| ESP32 Dev Module (ESP32-WROOM-32, 38 pin) on a screw-terminal expansion board | the brain; Wi-Fi and Bluetooth are not used |
| HW-617 (PCA9548A) I2C mux at 0x70 | all VL53L0Xs share the same address, so each gets its own channel |
| 2 x N20 gear motors with encoders | drive |
| DFRobot DRI0044 (TB6612) motor driver | drives both motors |
| 3S Li-ion battery + 5 V UBEC | power, and clean 5 V for the ESP32 |
| One push button + the onboard LED | START / STOP and a ready light |
| 3D-printed 2-layer chassis (Bambu Lab A1 mini) | 160 x 160 mm, wheels at the back, ball caster at the front |

### Pins

| What | ESP32 pin |
|---|---|
| Left motor DIR / PWM | 26 / 25 |
| Right motor DIR / PWM | 32 / 33 |
| Right encoder A / B | 16 / 17 |
| I2C for the lasers + mux (Wire), SDA / SCL | 21 / 22 |
| I2C for the MPU6050 only (Wire1), SDA / SCL | 23 / 27 |
| START button (to GND) | 15 |
| LED | 2 |

## SLAM method

Our SLAM is **dead-reckoning localisation + an occupancy-grid map, with a wall-alignment correction**. It runs fully on the ESP32 while the robot drives. Nothing about the arena is known before the run.

**1. Localisation (where am I?)**
- Every loop (about 30 ms) the robot reads the right wheel encoder (distance moved) and the gyro (how much it turned).
- Heading = gyro turn rate x time, added up. Position = distance moved, split into x and y using the heading. The start pose is the centre of the start spot (150, 150 mm), facing along the bottom wall.
- Gyro drift is fixed by the walls: when the robot is driving along a long straight wall, R1 and R2 are equal, so the robot must be exactly parallel to that wall. The arena walls are at 0°, 90°, 180° or 270°, so the heading is pulled a little towards the nearest one each loop (only if it is within 30°). If that wall is one of the outer walls, the distance to it also corrects x or y. This keeps the map straight and stops the position drifting.

**2. Mapping (what is around me?)**
- The arena is 3000 x 3000 mm, so the map is a 30 x 30 grid of 100 mm cells. Cell (0, 0) is the start corner.
- Each laser reading is drawn as a ray from the sensor's real position on the robot. Cells along the ray get a "free" vote (−1), the cell where the beam hit gets a "wall" vote (+3).
- One reading means nothing. After many readings the real walls have high scores and noise stays low.
- Readings that hit the outer arena walls are skipped (the outer walls are outside the 30 x 30 grid).

**3. Building the final map (end of the run)**
- Each cell becomes WALL (score ≥ 5), FREE (score ≤ −2 or the robot drove over it) or UNKNOWN.
- Closed areas the robot could never see inside (like the inside of the central square and the obstacle blocks) are filled in as wall, using a flood fill from every cell the robot visited.
- The finished map is saved to the ESP32's flash and sent over USB to the laptop, which only draws it on the HDMI screen. The laptop does not change it.

**4. Navigation (where do I go?)**
- Right-hand wall following (explained in [How it drives](#how-it-drives)). In this arena every obstacle is fixed to a wall, so following one wall goes all the way round and brings the robot back to the start.
- After at least 3 m of driving, if the robot's position is within 250 mm of the start, it stops by itself (return to start).

**5. Surviving resets**
- The map and the "run is going" flag live in RTC memory, which survives a watchdog reset. If the ESP32 ever resets during a run, it carries on with the same map.

## Start steps

1. Install the Arduino IDE, the **esp32 by Espressif** board package (3.3.x) and the **VL53L0X** library by Pololu.
2. Open `terra/terra.ino`, pick the board **ESP32 Dev Module**, and upload.
3. Put the robot on the centre of the start X, facing along the wall that is on its **right**.
4. Switch the power on. Keep it still. The LED is off (or blinks) while it starts up and the sensors are checked. It comes **on and stays on** when the robot is ready.
5. Press START once. The LED goes off and the run starts after about 0.6 s (the gyro calibrates first, so don't touch it).
6. The robot stops by itself when it is back home. Press START again any time to stop it.
7. Plug the robot into the laptop with USB. Terra Link (in `tools/terra-link`, install once with `Install_Terra_Link.bat`) downloads the run and opens the map full screen on the HDMI display.

Serial Monitor (460800 baud) commands while waiting: `s` = one reading from every sensor, `m` = motor test (wheels in the air).

## Where each part is in the source code

All robot code is in `terra/terra.ino`. The laptop side is in `tools/terra-link/Terra_Link.ps1`.

| Part | Functions in `terra/terra.ino` |
|---|---|
| Sensor reading | `muxSelect`, `initSensor`, `readSensor`, `readOptional`, `median3`, `readEnc`, `initEncoder` |
| Gyro | `initGyro`, `calibrateGyro`, `measureBias`, `updateGyro`, `mpuGz` |
| **Localisation** | `updatePose` (encoder + gyro dead reckoning), `wallFix` (heading correction from straight walls), `mapHeading` |
| **Mapping** | `resetMap`, `mapRay` (ray drawing), `addCell` (wall / free votes), `buildFinalMap` (wall / free / unknown, noise removal, flood fill), `saveMap` |
| **Navigation** | `loop` (modes W / T / P / C / S / K, speed control, return-to-start check), `setMotor`, `rampTo`, `limitPair` |
| Run control | `beginRun`, `endRun`, `checkButton`, `setActive` |
| Safety | `motorSafety` (stops motors if the loop freezes), `startLoopWdt`, `feedWdt`, `restartI2C` |
| Logs | `startLog`, `writeLog`, `stopLog`, `bootLog`, `exportRuns`, `sendFile` |
| Showing the map | `tools/terra-link/Terra_Link.ps1` reads the finished map over USB and draws it (30 x 30, start bottom-left) |

## No stored map

- There is **no map, layout, path or list of moves** anywhere in this repository or on the robot before a run.
- At the start of every new run, `beginRun` calls `resetMap`, which clears the whole grid to zero (`memset`). The only thing set is the start pose. Every wall in the final map comes from a laser reading taken during that run.
- The robot never reads an old map file. Map files (`/mapN.bin`) are only *written* at the end of a run, and Terra Link deletes them from the robot after copying them to the laptop.
- The only time an old map is kept is when the ESP32 resets in the middle of the *same* run (checked with a run number and checksum in `mapValid`).
- The driving is purely reactive (wall following from live sensor readings), so it would work the same in any arena layout.
- Logs and saved maps are kept out of this repository on purpose (see `.gitignore`).

## How it drives

Every loop (about 30 ms) it reads the lasers and the gyro and picks one of a few modes:

- **W - wall follow.** Both right sensors see the wall. It stays 140 mm from it and keeps R1 and R2 equal so it stays parallel. A P controller on the distance plus one on the angle.
- **T - turn left.** A wall in front (under 210 mm), or the front right corner is about to touch a wall. It spins left on the spot until the front is clear and the gyro says it has turned enough, or it is parallel to the new wall. If it gets stuck spinning against a wall, it backs off first.
- **P - passing a wall end.** R1 lost the wall but R2 still sees it. Keep going straight for a moment.
- **C - corner.** No wall on the right at all, so it curves right round the corner, with the turn speed controlled by the gyro.
- **S - seek.** At the start, if there is no wall on the right yet, drive straight until a wall shows up on the right or in front.
- **K - kick.** If the right motor is driven but its encoder is not moving for half a second, it gets a short burst of full power.

Speed goes down smoothly as the front wall gets closer, so it's quick on straights and doesn't slam into corners.

## Our arena run on 8 Dec

Our run did not start. The robot sat on the start X for the full 5 minutes and pressing START did nothing.

What we think happened (from reading our own code after the run): when the robot is switched on, `setup()` waits until the FRONT, R1 and R2 lasers all answer. That wait never gives up, and the START button is not read during it. Our front laser has had a loose connection (it needed 14 restarts in our last practice run), so if it did not answer at power-on, the robot stayed in that wait forever, with the LED blinking, and every START press was ignored.

The lesson: a start-up check that can wait forever is as bad as a crash. The fix is to give the wait a time limit and start anyway with the front distance estimated from the front-left laser, which the code already does once a run is going.

## Things that went wrong in testing

We went through 26 versions, almost all from problems we only found by running the robot and reading its logs:

- **The ESP32 kept resetting mid run.** First we blamed the encoder interrupts, so we moved encoder counting to the ESP32's hardware pulse counter (PCNT). The resets got rarer but didn't stop.
- **Finding the real cause.** We made the code leave a "breadcrumb" in RTC memory before every step of the loop. After every crash, the last breadcrumb was a gyro read. A low battery made the shared I2C bus noisy.
- **The gyro got its own wires.** We moved the MPU6050 to the ESP32's second I2C controller (Wire1, GPIO 23/27). After that: zero gyro crashes.
- **If it does crash, it doesn't lose the run.** A watchdog resets the board if the loop hangs, and because the run flag and the map live in RTC memory, it carries on.
- **START sometimes did nothing.** A button interrupt on a long, noisy wire fired thousands of times a second and starved the program. We removed the interrupt and poll the button every 5 ms instead.
- **Bad gyro calibration.** Now it only accepts a calibration if the robot was really still and the value is sane.
- **Zig zag turns.** The front right sensor triggered turns too early. Now it only counts when it's very close.
- **Motor safety.** If the main loop freezes, a separate timer stops both motors within half a second.
- **Front laser rescue.** If the front sensor stops answering during a run, it is restarted, and until then the front distance is estimated from the front-left sensor.
- **No wall at the start.** If there is no wall on the right at the start, it drives straight until it finds one instead of circling.
- **Moving to a 3S battery.** Voltage dips were rebooting the ESP32 (brown-out), so the brown-out reset is turned off. Right corners are now gyro-controlled at 60 °/s because a fixed arc turned too slowly at the new voltage.

## Folder layout

```
terra/terra.ino          the robot code (v26e, as run on 8 Dec)
tools/terra-link/        laptop side: downloads the run over USB and draws the map
```

## Team

Built by Aaradhy and team for IPSC IT Fest 2026.
