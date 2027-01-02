# Code explained

What every part of the robot code does and how it fits together. Matches `main` as of 2026-12-15 (FTC SDK 12.0, Pedro Pathing 3.0.1, BIOBUZZ season, robot config `26season`). For a longer walkthrough with every control and setting, see the team's PDF guide (FTC-Code-Guide.pdf).

## Contents

1. [Repo map](#1-repo-map)
2. [How an OpMode runs](#2-how-an-opmode-runs)
3. [Field and coordinate rules](#3-field-and-coordinate-rules)
4. [Where to change settings](#4-where-to-change-settings)
5. [Pedro setup (`pedro/`)](#5-pedro-setup-pedro)
6. [Autonomous OpModes](#6-autonomous-opmodes)
7. [TeleOp OpModes](#7-teleop-opmodes)
8. [Test and tuning OpModes](#8-test-and-tuning-opmodes)
9. [Shared helpers](#9-shared-helpers)
10. [Hardware names](#10-hardware-names)
11. [Things to confirm on the robot](#11-things-to-confirm-on-the-robot)

## 1. Repo map

| Path | What it is |
|---|---|
| `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` | All team robot code, in the folders below. |
| `.../config/` | `RobotConfig.java`, the shared settings, and `FieldMap.java`, the field as coordinates. |
| `.../subsystems/` | Shared helpers: `AutoAim`, `TurretAim`, `ShotTable`, `TurretGuard`, `TurretMotor`, `FlywheelPIDF`, `FlowerRamp`, `HiveTags`, `AngleHistory`, `BallSensors`, `RgbLight`. |
| `.../teleop/` | `RedTeleOp`, `BlueTeleOp`, `RedOdoTest`, `BlueOdoTest`, `OdoAimTest`, `IntakeTeleOp`. |
| `.../auto/` | The 4 full autos. Park autos and Red/Blue Auto Dead are in `auto/park/`; `ExpirAuto` and the "(expir)" autos are in `auto/expir/`. |
| `.../testing/` | Turret Test, Hood Test, Ramp Test, Color Test, Flywheel Tuner Data (with `FlywheelStats`), AprilTag Testing. |
| `.../pedro/` | Pedro Pathing setup (`Constants.java`) and the official AutoTune procedures. |
| `FtcRobotController/` | The stock FTC SDK 12.0 app and samples. The team does not edit it. |
| `build*.gradle`, `settings.gradle`, `gradle/`, `gradlew`, `libs/` | The build. FTC SDK 12.0, Pedro `revhub:3.0.1` and `tuning:1.0.1`. Do not edit. |
| `doc/HARDWARE_CONFIG.md` | Every device name with its hub and port. |
| `doc/PEDRO_TUNING_CHECKLIST.md` | Step-by-step drivetrain tuning with AutoTune. |
| `doc/` | This file, the field map (`field-map.svg`), hardware photos, flywheel logs, Pedro visualizer path files (`pedro-visualizer/`), SDK legal and media files. |
| `archive/` | Last season's code and the old servo Turret Test. Not built. |
| `website/` | The team website. Not robot code. |

## 2. How an OpMode runs

Every OpMode extends `OpMode` and has four methods:

- `init()` runs once at INIT. It finds hardware by name, sets motor modes, builds paths and sets the start pose. Nothing moves, except that `blockerservo` closes in the OpModes that can shoot.
- `start()` runs once at START.
- `loop()` runs about every 10 ms until STOP. It calls `follower.update()`, the flywheel PIDF and `ramp.update()` every pass, then decides what to do. It never waits or sleeps.
- `stop()` turns everything off. Autos also call `saveAutoEndPose(follower.pose())`.

**Auto to TeleOp pose.** The auto's end pose goes into `RobotConfig.autoEndPose`. When `USE_AUTO_END_POSE` is true, Red/Blue TeleOp starts from it and clears it at START. If TeleOp is restarted within `TELEOP_RESUME_SECONDS` (60), it carries on from where it was. Otherwise it starts in the corner next to our parking (`FieldMap.start`, section 3). Telemetry says "from auto", "TeleOp restarted" or "default start".

**Turret zero.** Every auto zeroes the turret encoder at INIT, so the turret must face straight ahead then. Red/Blue TeleOp keep that zero (`TurretMotor.java`), so restarting TeleOp does not move the turret limits. Check the angle shown after INIT: if it is wrong, face the turret straight ahead and press gamepad 2 X before START. Every other OpMode keeps the zero too.

OpModes appear on the Driver Station because the SDK finds every `@TeleOp` / `@Autonomous` class at startup and lists it by `name`.

## 3. Field and coordinate rules

All autos, `FieldMap`, `TurretAim` and `ExpirAuto` use the Pedro Pathing 3 frame, in inches:

- Origin at the bottom-left corner of the 144 x 144 in field. Audience wall `y = 0`, far wall `y = 144`, red wall `x = 0`, blue wall `x = 144`.
- Heading in degrees counter-clockwise from +x: 0 faces the blue wall, 90 faces away from the audience, 180 the red wall, 270 the audience.
- Red is blue turned 180 degrees about the field center: `x -> 144 - x`, `y -> 144 - y`, heading + 180. Close Blue starts at (83, 135), Close Red at (61, 9).
- The robot is 14.5 in wide (front and back) and 18 in long (sides). Its center is 9 in from a wall it backs into, and 7.25 in from a wall along its side.

![Field map in inches](field-map.svg)

| `FieldMap.java` | Red | Blue |
|---|---|---|
| TeleOp and Far auto start, the corner next to parking | (9, 136.75), heading 0 | (135, 7.25), heading 180 |
| End of TeleOp, parked in the middle of the LOADING ZONE | (9, 108), heading 0 | (135, 36), heading 180 |
| LOADING ZONE | x 0 to 11, y 96.4 to 119.8 | x 133 to 144, y 24.3 to 47.7 |
| CELL on the audience half | (59.25, 55.5) | (84.75, 55.5) |
| CELL on the far half | (59.25, 88.5) | (84.75, 88.5) |

FLOWERS (middle of the ball hole): far wall (48, 141.5), blue wall (141.5, 96), audience wall (96, 2.5), red wall (2.5, 48).

**Placing the robot in the start corner, same for both alliances:** back flat on our own wall, left side flat on the end wall. The front then points straight across the field, and our CELL on that half is 41 degrees to the right, 74 in away. Facing this way the turret can follow the HIVE on our whole side of the field without turning the robot. Watch two FLOWERS: one on the end wall, 26 in straight ahead of the corner, and one on our own wall just past the halfway line (keep the robot's back 8 in off that wall there).

The HIVE (BIOBUZZ Competition Manual TU06, section 9): one structure in the middle, pivot at (72, 72). The red HIVE is centered at `x = 59.25`, the blue at `x = 84.75`. Each is a seesaw with a CELL at the audience end (`y = 55.5`) and one at the far end (`y = 88.5`), 58.3 in high. Only the raised CELL scores, and in the manual's drawings its opening faces its own half of the field. A match starts with red's audience CELL and blue's far CELL raised, so the CELL nearest each start corner is down until the HIVE tips. The CELL numbers come from the manual's drawings, so measure them on a real field.

## 4. Where to change settings

| File | What is in it |
|---|---|
| `RobotConfig.java` | Start pose for each auto spot (`CLOSE_RED_START_X/Y/HEADING_DEG` and so on, shared by the full and park auto for that spot; the Far ones come from `FieldMap.start`), hardware names, intake power (`INTAKE_MOTOR_POWER` -1.0), blocker positions (`BLOCKER_OPEN_POS` 0, `BLOCKER_CLOSED_POS` 0.5), light and ball color sensors (`RGB_*`, `*_YELLOW_*`), turret motor (`TURRET_STICK_MIN_POWER` 0.10, `TURRET_STICK_MAX_POWER` 0.45, `TURRET_STICK_DEADZONE` 0.15, `TURRET_MAX_LEFT_DEG` 80, `TURRET_MAX_RIGHT_DEG` 80, `TURRET_DIRECTION` -1), backspin ramp (`HOOD_*`), flywheel (`FLYWHEEL_P/I/D/F`, `FLYWHEEL_MAX_RPM` 2500), `AUTO_FLYWHEEL_PERCENT` (75, so autos shoot at 1875 motor RPM), rev-up wait, shot table. |
| `FlowerRamp.java` | Ramp `SPEED` and servo ranges. The floor and top are in `RobotConfig.java`: `FLOWER_RAMP_DOWN_POS`, `FLOWER_RAMP_UP_POS` (`EXPIR_RAMP_*` for the expir autos). Spots saved by Ramp Test on the hub override the first two. `FLOWER_RAMP_OUT_IN` 5 is how far the lowered ramp sticks out past the robot's front. It is a guess: measure it, because it sets how far from a flower the full autos stop (`FLOWER_STOP_IN`). |
| `TurretGuard.java` | Stops the turret at its limits, or if its encoder is not counting (a turret that does not move at low power first gets a push at 0.2), and slows it as it gets close to a limit, in every OpMode that turns it except Turret Test (limits only). The limits are `TURRET_MAX_LEFT_DEG` 80 and `TURRET_MAX_RIGHT_DEG` 80 in `RobotConfig.java`. |
| `FieldMap.java` | The field in inches: HIVE and CELL positions, the halfway line, FLOWERS, the robot's size, and the start corner (TeleOp and Far autos) and TeleOp parking spot of each alliance. |
| `TurretAim.java` | Turret pivot offset (`PIVOT_FORWARD_IN` -5.5), shooter height. |
| `pedro/Constants.java` | Drive motor names and directions, Pinpoint pod offsets, tuned path-following values. Only replace with AutoTune output. |
| `ExpirAuto.java` | Settings for the "(expir)" autos: shot time, intake time, flower reach-in, time limits. |

Path points and per-path waits stay in each auto.

## 5. Pedro setup (`pedro/`)

`Constants.java` has three blocks that AutoTune generates, plus a factory:

1. `drivetrainConfig` (Mecanum): `FrontLeft`, `BackLeft` reversed, `FrontRight`, `BackRight` forward. `manualBrakeMode` is on.
2. `localizerConfig` (goBILDA Pinpoint, swing arm pods): device `pinpoint`, `xPodOffset` 3.625 in (left of center), `yPodOffset` -7.0 in (behind center), re-measured 2026-12-09.
3. `foresightConfig`: tuned braking, translational and heading gains and maximum speeds (Foresight rerun 2026-12-10).
4. `Constants.create(hardwareMap)` builds the `Follower`. Every auto, Red/Blue TeleOp and AprilTag Testing call it once in `init()`.

`Tuning.java` registers four AutoTune procedures (Mecanum, Pinpoint, Foresight, Tests), run from a laptop at `http://192.168.43.1:10158`. The OTOS, OctoQuad, ThreeWheel and TwoWheel tuners in `procedures/` are official copies this robot doesn't use.

## 6. Autonomous OpModes

All shooting autos spin the flywheel to `AUTO_FLYWHEEL_PERCENT` (75% of 2500 = 1875 motor RPM), held by `FlywheelPIDF`. At each flower they wait for the ramp to be down, drive 5 in forward into the flower, intake 2 s and back out 5 in (the ramp lands about 3 in short of the flower). The full autos stop with the robot's center 22 in from the flower's wall, so the ramp comes down in the open and not on the flower. They end with 3 in back and 3 in left, each move limited to 1 s. Every full and dead auto ends partly in our LOADING ZONE (PARK points) and off the wall (LEAVE points).

The four full autos shoot for `AUTO_SHOOT_MS` (4.5 s, blocker open and intake on), and every drive has a time limit (`AUTO_DRIVE_*`), so a blocked robot moves on.

### 6.1 Full autos (`Close/Far` + `Red/Blue` + `Alliance1`)

Hand-written state machines in `loop()`.

**Close** (start (83, 135) facing 270 for blue): rev the flywheel (at least 0.8 s, at most 3 s) -> Path 1 to (83, 110) -> shoot 4.5 s -> Path 2 curves around the HIVE to (122, 94), turning to face the blue wall -> slide 2 in left onto the flower's middle line (y 96, from `FieldMap.FLOWERS`), wait for the ramp, reach in, intake, back out -> Path 3 to (128, 50), turning around -> back up 3 in -> 3 in left, ending near (131, 47).

**Far** (start in the corner next to parking, like TeleOp: (135, 7.25) facing 180 for blue): wait 5 s for the partner -> rev -> Path 1 to (87, 31), turning right to face the HIVE -> shoot 4.5 s -> Path 2 to (96, 22), turning around to face the flower -> reach in, intake, back out -> Path 3 back to (87, 31) -> shoot 4.5 s -> Path 4 to (132, 31.7) -> 3 in back, 3 in left. Path 4 starts by 26 s (`PARK_BY_S`), even if the second shot is not finished.

### 6.2 Park-only autos

- `Close/Far Red/Blue Dead Auto` (`*AlliancePark.java`): follow one or two paths to the park spot and stop. No mechanisms. Same start spots as the full autos. Close drives along our wall, past the flower, to (12, 97) for red; Far slides sideways out of the corner to (13, 108).
- `Red Auto Dead` / `Blue Auto Dead`: drive 46 in straight ahead from wherever the robot is placed, then stop. They clear `autoEndPose`, so TeleOp starts in the corner (`FieldMap.start`).

### 6.3 Experimental "(expir)" autos

`ExpirAuto.java` is an engine: each auto lists steps in `route()` (`drive`, `shoot`, `intake`, `move`, `pause`, `park`) and the engine runs them with a time limit on every step, so a blocked robot moves on. A shot waits until the robot has stopped and the flywheel is at speed, then opens the blocker and runs the intake for 3.5 s. `parkBy(seconds)` starts the park drive by that time no matter what. `maxSpeed(...)` slows a drive that ends near a wall.

| Auto | Route |
|---|---|
| Close Blue Alliance 1 (expir) | Path from the team's visualizer picture: shoot at (83, 110), flower at (130.5, 92), park in the blue box (134, 40.6). |
| Far Red Alliance 1 (expir) | Wait 5 s, shoot at (57, 113), flower at (47.4, 131.4), shoot again, park in the red box (10, 112.3). |
| Close Blue 2 Tip (expir) | Shoot the near CELL to tip the HIVE, flower 1, drive around the HIVE and shoot the other CELL from (87, 31), flower 2 at (96.6, 12.6), shoot again for a second tip, park at (133, 35). Parks by 27 s. |
| Close Red 2 Tip (expir) | The same route turned 180 degrees for red. |

## 7. TeleOp OpModes

### `RedTeleOp.java` ("Red TeleOp")

The match TeleOp. Driving goes through Pedro (`follower.manual`), so odometry keeps tracking.

| Control | Action |
|---|---|
| GP1 left stick / right stick X | Drive and strafe / turn (turn scaled by 0.6) |
| GP1 left bumper (hold) | Slow mode (0.4) |
| GP1 Y / X | Reset the heading (robot pointing straight away from our own wall) / reset the pose to the start corner (push the robot in first) |
| GP2 A | Flywheel on/off |
| GP2 D-pad up/down, right/left | Flywheel +5% / -5%, +1% / -1% (starts at 75% = 1875 motor RPM) |
| GP2 Y | Auto shot on/off (starts off): flywheel speed and hood follow the distance |
| GP2 B | Intake on/off. It stops while the robot is full (both color sensors see yellow, the light is green) |
| GP2 right trigger (all the way) | Shoot: blocker opens + intake, even when full. Let go = blocker closes |
| GP2 X (hold) | Reverse intake (unjam), blocker closed, red light. Wins over the trigger |
| GP2 left trigger (hold) | Flower ramp down; let go = up |
| GP2 RB / LB (hold) | Hood (backspin ramp) up / down |
| GP2 right stick X | Turret, faster the further you push (up to 0.45 power). Stops 80 degrees left and right of the turret zero (set in auto). Wins over auto-aim while it is pushed |
| GP2 right stick button | Auto-aim on/off (starts off): the turret keeps pointing at our CELL on the robot's half of the field |
| GP2 left stick button | Camera on/off (starts on). Off = aim with odometry alone |
| GP2 BACK | Flywheel, intake, auto-aim and auto shot off |

**Auto-aim** (`AutoAim.java`) only turns the turret. It aims at our CELL on the robot's half of the field, and switches to the other one 2 in past the halfway line (`y = 72`). While the camera sees that CELL's AprilTags, the turret points where they are. Without them (no camera, camera turned off, tags out of view) odometry and `FieldMap` give the direction, and the last camera correction stays. If the two are more than 15 degrees apart the camera still wins, and the Driver Hub says to check the start spot. Auto shot uses the same CELL. Resetting the pose (GP1 X or Y) or turning the camera off clears the correction.

**Auto shot** (GP2 Y) looks up the flywheel speed and the hood position for the current distance in `SHOT_TABLE`. A still turns the flywheel on. Pressing the D-pad or a bumper turns auto shot off and carries on by hand from the current speed and hood. To add a tested shot: find a speed and hood that score, then copy the Driver Hub's "SHOT_TABLE row" line into `RobotConfig.java`. The tags fix the direction; they do not measure the distance. It comes from odometry, so check the Distance line with a tape first, and reset the pose (GP1 X in the start corner) if it is off. A shot is blended with the shots on either side; past the closest and farthest shots those numbers are held and the Driver Hub says so. The hood does not move where it was not measured (0).

### `BlueTeleOp.java` ("Blue TeleOp")

Extends `RedTeleOp` and only overrides `alliance()`, so auto-aim, auto shot and the distance readout use the blue HIVE, and it starts in the blue corner.

### `RedOdoTest.java`, `BlueOdoTest.java` ("Red Odo Test", "Blue Odo Test")

The match TeleOps, always starting in the corner. The top of the Driver Hub shows where the robot is on the map, which way it faces, which half it is on, how far the parking spot and the nearest FLOWER are, and every HIVE tag the camera sees. The test steps are at the top of `RedOdoTest.java`. They need the real field positions; odoAimTest is the one for the practice hive.

### `OdoAimTest.java` ("odoAimTest")

Extends `RedTeleOp` and replaces `updateTurret()` and the start pose ((72, 12), facing 90, where its practice hive point was measured from). The turret aims at the open CELL of the chosen HIVE from odometry, with a smoothed AprilTag correction. GP2 left stick button switches the HIVE, right stick button turns the aim on or off, and right stick X turns the turret by hand while the aim is off. Unfinished: the aim starts off until `CELLS_MEASURED` is true, and the CELL aim points still need measuring.

### `IntakeTeleOp.java` ("IntakeTeleOp")

An older TeleOp that drives the wheels directly (no Pedro). GP2 B toggles the intake, right trigger opens the blocker and runs the intake, left trigger lowers the flower ramp, right stick turns the turret. No flywheel.

## 8. Test and tuning OpModes

| OpMode | What it is for |
|---|---|
| Turret Test (`Turrettest.java`) | Fixed-power checks with no PID. GP2 A flywheel on/off (starts at 50%), D-pad changes power, Y full power, X resets the max RPM readout, bumpers turn the turret at 0.3, B intake, right trigger blocker + intake. |
| Flywheel Tuner Data | Test 1 (A) spin-up: K, tau, noise. Test 2 (B) ball dip and the F that holds that speed. Test 3 (Y) PID check: rise, overshoot, steady error, each ball's dip and recovery. D-pad left/right picks P, I or F and the bumpers change it live. Logs to `/sdcard/FIRST/flywheel_<time>.csv`; pull them with `bash ~/code/FTC-install/pull-flywheel-logs.sh`. |
| Hood Test | B turns the hood servo on and off (it starts off). D-pad and bumpers step it past the `RobotConfig` limits, from 0.00 to 1.00 (the whole travel of the servo, about 300 degrees), A marks all the way down, Y all the way up. Shows `HOOD_MIN_POS`, `HOOD_MAX_POS` and `HOOD_UP_SIGN` to copy into `RobotConfig.java`. |
| Color Test | Shows the red, green, blue and hue of every color sensor in the robot configuration, to check the wiring. |
| Ramp Test | D-pad and bumpers move the flower ramp; A saves the floor, Y saves the top (files on the hub), LT tests the motion, X deletes the saved spots. |
| AprilTag Testing Red / Blue | Drive while the turret centers itself on the open HIVE CELL's 4 AprilTags. Each run is recorded to `/sdcard/FIRST/aim_<time>.csv` for tuning. |

## 9. Shared helpers

- **`FlywheelPIDF.java`**: power = F x target + P x error + I x integral + D x change, with F scaled by 12 V / battery volts. The integral only builds within 300 RPM of the target. Gains are in `RobotConfig.java`, set 2026-12-28 for the geared shooter (not checked yet). The old shooter's (P 0.000342, I 0.0004, F 0.000214) were checked on 2026-12-13: rise 0.27 s, steady error 0, each ball recovered in 0.18 s at 2700 RPM.
- **`FlowerRamp.java`**: two servos (`rampServo`, and `rampServo2` reversed) get the same position. Nothing moves at INIT; the first `update()` after START sends the ramp up. `lower()` / `raise()` set the target and `update()` moves toward it at `SPEED`.
- **`TurretAim.java`**: from the robot pose and `FieldMap`, the CELL on the robot's half of the field (`y >= 72` = far CELL), the turret angle (limited to 80 degrees left and right) and the flat distance used by the shot table. No hardware.
- **`AutoAim.java`**: the turret angle for Red/Blue TeleOp, the camera first, odometry as the backup (`TAG_BLEND`, `CHECK_DEG`, `LINE_BAND_IN`). When the CELL is out of reach it waits at one limit. No hardware; run its `main()` on a computer to check it.
- **`ShotTable.java`**: blends the tested shots in `SHOT_TABLE` (`RobotConfig.java`) into a flywheel speed and hood position for a distance. 0 means not measured. No hardware; run its `main()` on a computer to check it.
- **`HiveTags.java`**: opens `Webcam`, knows the 16 HIVE AprilTag IDs (30 to 45), finds the middle of a CELL's tag row and turns it into turret power. `isNewFrame()` says if a reading is new. Aiming speed is `AIM_*`; `CAMERA_RIGHT_IN` corrects for the camera sitting 4 cm right of the flywheel.
- **`AngleHistory.java`**: where the turret pointed when a camera frame was taken, so the tag aim does not overshoot.
- **`BallSensors.java`**: reads `topcolor` and `bottomcolor` 10 times a second. The robot is full when both see yellow for `FULL_CONFIRM_SEC`. The yellow limits in `RobotConfig.java` are first guesses: tune them with the numbers on the Driver Hub. Without both sensors it is never full.
- **`RgbLight.java`**: the light on `rgbLight`. It changes color every 3 s; the TeleOps hold it green when full and red while X is held.
- **`FlywheelStats.java`**: scores Flywheel Tuner Data's test 3.

## 10. Hardware names

These must match the Driver Hub configuration exactly, or INIT crashes (only the ones marked optional may be missing). Hub and port for each are in [HARDWARE_CONFIG.md](HARDWARE_CONFIG.md).

| Name | Used by | Notes |
|---|---|---|
| `FrontLeft`, `BackLeft`, `FrontRight`, `BackRight` | `pedro/Constants.java`, `IntakeTeleOp` | Drive motors |
| `pinpoint` | `pedro/Constants.java` | goBILDA Pinpoint odometry |
| `flywheel` | autos, TeleOps, test OpModes | Shooter wheel (72 mm compliant wheel, 1:1 belt) |
| `intakemotor` | autos, TeleOps, Turret Test, Flywheel Tuner Data | Intake. Also feeds the balls to the flywheel when the blocker is open |
| `blockerservo` | autos, TeleOps, Turret Test, Flywheel Tuner Data | Holds balls back; opens to shoot |
| `topcolor`, `bottomcolor` | TeleOps, Color Test | Ball color sensors. Optional |
| `rgbLight` | every OpMode except Hood Test and the Pedro tuning ones | Indicator light. Optional |
| `turretmotor` | autos (zero only), TeleOps, Turret Test, AprilTag Testing | Turns the turret (see Turret zero in section 2) |
| `turretServo` | Red/Blue TeleOp, Hood Test | Hood, also called the backspin ramp (the name is historical) |
| `rampServo`, `rampServo2` | `FlowerRamp` | Flower ramp servos |
| `Webcam` | `HiveTags` | AprilTag camera |

## 11. Things to confirm on the robot

1. **Shot speed.** Autos and TeleOp start at 1875 motor RPM, 75% of what the geared shooter can reach. That speed and the gains still need test shots. `SHOT_TABLE` is empty, so auto shot changes nothing until tested shots are added. Do items 2 and 3 first: the distances in the table come from them, so changing them later means testing the shots again.
2. **Turret geometry.** `PIVOT_FORWARD_IN`, `PIVOT_LEFT_IN`, `SHAFT_AHEAD_IN` and `SHOOTER_Z_IN` in `TurretAim` are estimates. Measure them. (`TURRET_TICKS_PER_DEG` was checked 2026-12-28.)
3. **CELL positions** (`FieldMap.java`). Worked out from the manual's drawings; measure on a real field. Auto-aim depends on them and on `PIVOT_FORWARD_IN` whenever the tags are out of view. Auto shot always depends on them.
4. **Hood range.** `HOOD_MIN_POS`, `HOOD_MAX_POS` and `HOOD_UP_SIGN` are not measured: run Hood Test before moving the hood in a TeleOp.
5. **"(expir)" autos.** Not yet run on the robot. The 2 Tip autos finish with little time to spare.
6. **Older Close autos' end moves.** They end near a corner, so the last 3 in back and 3 in left push into walls (the 1 s limit stops them).
