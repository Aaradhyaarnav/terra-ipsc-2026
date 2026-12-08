# Terra

Terra is a small ESP32 robot we built for **Terra Incognita**, the robotics event at IPSC IT Fest 2026 (The Doon School, Dehradun, 8 to 10 Dec).

The job sounds simple: put the robot in an arena it has never seen, let it find its own way around, and come back with a map. No remote, no help once START is pressed.

Terra does it by hugging the right hand wall, the same trick you'd use to get out of a hedge maze. While it drives, it keeps track of where it is and marks every wall its lasers hit on a 30 x 30 grid. When it gets back to where it started, it stops on its own and the map is ready.

## Sensors and parts

| Part | What it does |
|---|---|
| ESP32 Dev Module (ESP32-WROOM-32, 38 pin, on a screw-terminal expansion board) | the brain |
| 5 x VL53L0X laser distance sensors | front, front left, front right, and two on the right side |
| HW-617 (PCA9548A) I2C mux (0x70) | all VL53L0Xs share the same address, so each one gets its own channel |
| MPU6050 (on its own I2C bus) | gyro, used for measuring turns and keeping the heading straight |
| 2 x N20 gear motors with encoders | only the right encoder is used for distance |
| DFRobot DRI0044 (TB6612) motor driver | drives both motors |
| 2S Li-ion pack, 7.4 V 2200 mAh + 5 V UBEC | battery, and clean 5 V for the ESP32 |
| One push button + the onboard LED | START / STOP and a ready light |

The chassis plates and the sensor holders were 3D printed on a Bambu Lab A1 mini.

### Pins

| What | ESP32 pin |
|---|---|
| Left motor DIR / PWM | 26 / 25 |
| Right motor DIR / PWM | 32 / 33 |
| Right encoder A / B | 16 / 17 |
| I2C for the lasers + mux, SDA / SCL | 21 / 22 |
| I2C for the MPU6050 only (Wire1), SDA / SCL | 23 / 27 |
| START button (to GND) | 15 |
| LED | 2 |

Mux channels: front = 0, front left = 1, front right = 2, right front (R1) = 5, right back (R2) = 6.

## How it drives

Every loop (about 30 ms) it reads the lasers and the gyro and picks one of a few moves:

- **W - wall follow.** Both right sensors see the wall. It tries to stay 110 mm from it and keep R1 and R2 equal so it stays parallel. That's just a P controller on distance plus one on angle.
- **T - turn left.** Something is in front (under 170 mm), or the front right corner is about to touch a wall. It spins left on the spot and only stops once the front is clear and the gyro says it has turned enough, or it's already parallel to the new wall.
- **P - passing a wall end.** The front sensor on the right side (R1) lost the wall but the back one (R2) still sees it. Keep going straight for a moment.
- **C - corner.** No wall on the right at all, so it curves right to go around the corner.
- **S - seek.** At the start, if there is no wall on the right yet, drive straight until a wall shows up on the right or in front.
- **K - kick.** Our right motor sometimes stalls. If it's being driven but the encoder isn't moving for half a second, it gets a short burst of full power.

Speed goes down smoothly as the front wall gets closer, so it's quick on straights and doesn't slam into corners.

## SLAM method (how the map is built)

- Position comes from the right wheel encoder (distance) and the gyro (heading). Plain dead reckoning.
- Each laser reading is drawn as a ray: cells along the beam get marked a bit more "free", the cell where it hit gets marked a bit more "wall". One reading means nothing, but after a few passes the real walls stand out.
- Whenever the robot is driving along a long straight wall, it uses that wall to correct the heading drift from the gyro.
- At the end the raw scores are cleaned up into a final grid: wall, free, or unknown. Big areas it never saw (like the inside of a block) get filled in as solid.
- The map is kept in RTC memory, so even if the ESP32 resets in the middle of a run, it picks up where it left off with the map still there.
- After about 3 m of driving, if it's back within 25 cm of the start, it stops by itself.

## How to start it

1. Install the Arduino ESP32 core (esp32 by Espressif, 3.3.x) and the **VL53L0X** library by Pololu.
2. Open `terra/terra.ino`, pick **ESP32 Dev Module**, upload.
3. Put the robot on the start X, facing along the wall that is on its **right**, and switch on. The LED is off while it starts up and comes **on** when it's ready.
4. Press START once. The LED blinks fast to show the press was taken. Keep it still for a second, the gyro calibrates first. (A press made while it is still booting is remembered, so it is never lost.)
5. It stops on its own when it gets home, or press START again to stop it.

### Changing settings at the arena (no re-upload)

All tuning values (speeds, wall distance, turn angle, map thresholds, when to stop at home) can be changed over USB while the robot is waiting: open the Serial Monitor at 460800 and type `t` to list them, `set NAME VALUE` to change one (it is saved on the robot), or `reset` to go back to the values in the code. Each run's log records the values it used.

### Getting the logs and the map

Every run is saved to the ESP32's flash. On Windows, run `tools/terra-link/Install_Terra_Link.bat` once. After that, plugging the robot into the laptop is enough: Terra Link quietly downloads the new runs into a `logs` folder and opens the map in the browser.

Most of the tuning numbers at the top of `terra.ino` came from reading these logs after test runs.

## Things that went wrong (and what we changed)

This is version 27. Most of those versions were us chasing problems we only found by actually running the robot:

- **The ESP32 kept resetting mid run.** First we blamed the encoder interrupts, so we moved encoder counting to the ESP32's hardware pulse counter (PCNT), which needs no interrupts at all. The resets got rarer but didn't stop.
- **Then we found the real cause.** We made the code leave a "breadcrumb" in RTC memory before every step of the loop. After every crash, the last breadcrumb was a gyro read. Eight crashes out of eight. A low battery made the I2C bus noisy and the read would crash. So now the gyro is read less often, the I2C bus restarts itself if the lasers stop answering, and while waiting for START there's almost no I2C traffic at all.
- **If it does crash, it doesn't lose the run.** A watchdog resets the board if the loop hangs, and because the "run is going" flag and the map live in RTC memory, it just carries on.
- **START sometimes did nothing.** That turned out to be the robot rebooting at the moment the button was pressed. Fixed with the quieter waiting mode above, and now the LED tells you when it's actually ready.
- **Bad gyro calibration.** Sometimes the bias came out way off and the heading drifted. Now it only accepts a calibration if the robot was really still and the value is sane.
- **Zig zag turns.** The front right sensor was triggering turns too early. Now it only counts as a bump when it's very close.
- **The real fix for the crashes: the gyro got its own wires.** Even with a full battery the gyro read kept crashing now and then, always on the shared I2C bus with the mux and five lasers. We moved the MPU6050 to the ESP32's second I2C controller (Wire1, GPIO 23/27). The code looks for it there at power on and falls back to the shared bus if it isn't found. After the move, a 57 s test run had zero crashes.
- **START button.** The button is now read by a hardware interrupt as well as normal polling, so a press is caught even while the robot is busy or still booting. And while it waits for START it does no I2C at all, so nothing can hang at that moment.
- **Motor safety.** If the main loop ever freezes during a run, a separate timer stops both motors within half a second instead of letting the robot drive blind into a wall. Then the watchdog resets the board and the run continues.
- **Front laser rescue.** If the front sensor stops answering, it gets restarted, and until it is back the front distance is estimated from the front left sensor.
- **No wall at the start.** If there is no wall on the right when it starts, it drives straight until it finds one instead of circling.

## Folder layout

```
terra/terra.ino          the robot code
tools/terra-link/        laptop side: downloads logs and shows the map
```

## Team

Built by Aaradhy and team for IPSC IT Fest 2026.
