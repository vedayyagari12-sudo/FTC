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
| `.../config/` | `RobotConfig.java`, the shared settings. |
| `.../subsystems/` | Shared helpers: `AutoAim`, `TurretAim`, `TurretGuard`, `TurretMotor`, `FlywheelPIDF`, `FlowerRamp`, `HiveTags`, `AngleHistory`. |
| `.../teleop/` | `RedTeleOp`, `BlueTeleOp`, `OdoAimTest`, `IntakeTeleOp`. |
| `.../auto/` | The 4 full autos. Park autos and Red/Blue Auto Dead are in `auto/park/`; `ExpirAuto` and the "(expir)" autos are in `auto/expir/`. |
| `.../testing/` | Turret Test, Ramp Test, Flywheel Tuner Data (with `FlywheelStats`), AprilTag Testing. |
| `.../pedro/` | Pedro Pathing setup (`Constants.java`) and the official AutoTune procedures. |
| `FtcRobotController/` | The stock FTC SDK 12.0 app and samples. The team does not edit it. |
| `build*.gradle`, `settings.gradle`, `gradle/`, `gradlew`, `libs/` | The build. FTC SDK 12.0, Pedro `revhub:3.0.1` and `tuning:1.0.1`. Do not edit. |
| `doc/HARDWARE_CONFIG.md` | Every device name with its hub and port. |
| `doc/PEDRO_TUNING_CHECKLIST.md` | Step-by-step drivetrain tuning with AutoTune. |
| `doc/` | This file, hardware photos, flywheel logs, Pedro visualizer path files (`pedro-visualizer/`), SDK legal and media files. |
| `archive/` | Last season's code and the old servo Turret Test. Not built. |
| `website/` | The team website. Not robot code. |

## 2. How an OpMode runs

Every OpMode extends `OpMode` and has four methods:

- `init()` runs once at INIT. It finds hardware by name, sets motor modes, builds paths and sets the start pose. Nothing moves.
- `start()` runs once at START.
- `loop()` runs about every 10 ms until STOP. It calls `follower.update()`, the flywheel PIDF and `ramp.update()` every pass, then decides what to do. It never waits or sleeps.
- `stop()` turns everything off. Autos also call `saveAutoEndPose(follower.pose())`.

**Auto to TeleOp pose.** The auto's end pose goes into `RobotConfig.autoEndPose`. When `USE_AUTO_END_POSE` is true, Red/Blue TeleOp starts from it and clears it at START. If TeleOp is restarted within `TELEOP_RESUME_SECONDS` (60), it carries on from where it was. Otherwise it starts at `TELEOP_START_*` (72, 12, facing 90). Telemetry says "from auto", "TeleOp restarted" or "default start".

**Turret zero.** Every auto zeroes the turret encoder at INIT, so the turret must face straight ahead then. Red/Blue TeleOp keep that zero (`TurretMotor.java`), so restarting TeleOp does not move the turret limits. Check the angle shown after INIT: if it is wrong, face the turret straight ahead and press gamepad 2 X before START. Every other OpMode keeps the zero too.

OpModes appear on the Driver Station because the SDK finds every `@TeleOp` / `@Autonomous` class at startup and lists it by `name`.

## 3. Field and coordinate rules

All autos, `TurretAim` and `ExpirAuto` use the Pedro Pathing 3 frame, in inches:

- Origin at the bottom-left corner of the 144 x 144 in field. Audience wall `y = 0`, far wall `y = 144`, red wall `x = 0`, blue wall `x = 144`.
- Heading in degrees counter-clockwise from +x: 0 faces the blue wall, 90 faces away from the audience, 180 the red wall, 270 the audience.
- Red autos are the blue autos turned 180 degrees about the field center: `x -> 144 - x`, `y -> 144 - y`, heading + 180. Close Blue starts at (83, 136), Close Red at (61, 8).
- An 18 in robot's center can't get closer than 9 in to a wall.

The HIVE (BIOBUZZ Competition Manual TU06, section 9): one structure in the middle, pivot at (72, 72). The red HIVE is centered at `x = 59.25`, the blue at `x = 84.75`. Each is a seesaw with a CELL at the audience end (`y = 55.5`) and one at the far end (`y = 88.5`), 58.3 in high. Only the raised CELL scores. The CELL numbers come from the manual's drawings, so measure them on a real field.

## 4. Where to change settings

| File | What is in it |
|---|---|
| `RobotConfig.java` | Start pose for each auto spot (`CLOSE_RED_START_X/Y/HEADING_DEG` and so on, shared by the full and park auto for that spot), TeleOp start, hardware names, intake and feed powers (`INTAKE_MOTOR_POWER`, `FEED_POWER`, both -1.0), turret motor (`TURRET_STICK_MIN_POWER` 0.10, `TURRET_STICK_MAX_POWER` 0.45, `TURRET_STICK_DEADZONE` 0.15, `TURRET_MAX_LEFT_DEG` 80, `TURRET_MAX_RIGHT_DEG` 80, `TURRET_DIRECTION` -1), backspin ramp (`BACKSPIN_*`), flywheel (`FLYWHEEL_P/I/D/F`, `FLYWHEEL_MAX_RPM` 2500), `AUTO_FLYWHEEL_PERCENT` (75, so autos shoot at 1875 motor RPM), rev-up wait, shot table. |
| `FlowerRamp.java` | Ramp `SPEED` and servo ranges. The floor and top are in `RobotConfig.java`: `FLOWER_RAMP_DOWN_POS`, `FLOWER_RAMP_UP_POS` (`EXPIR_RAMP_*` for the expir autos). Spots saved by Ramp Test on the hub override the first two. |
| `TurretGuard.java` | Stops the turret at its limits, or if its encoder is not counting (a turret that does not move at low power first gets a push at 0.2), and slows it as it gets close to a limit, in every OpMode that turns it except Turret Test (limits only). The limits are `TURRET_MAX_LEFT_DEG` 80 and `TURRET_MAX_RIGHT_DEG` 80 in `RobotConfig.java`. |
| `TurretAim.java` | HIVE and CELL positions, turret pivot offset (`PIVOT_FORWARD_IN` -5.5), shooter height. |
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

All shooting autos spin the flywheel to `AUTO_FLYWHEEL_PERCENT` (75% of 2500 = 1875 motor RPM), held by `FlywheelPIDF`. At each flower they wait for the ramp to be down, drive 5 in forward into the flower, intake 2 s and back out 5 in (the ramp lands about 3 in short of the flower). They end with 3 in back and 3 in left, each move limited to 1 s.

The four full autos shoot for `AUTO_SHOOT_MS` (4.5 s, feeder and intake together), and every drive has a time limit (`AUTO_DRIVE_*`), so a blocked robot moves on.

### 6.1 Full autos (`Close/Far` + `Red/Blue` + `Alliance1`)

Hand-written state machines in `loop()`.

**Close** (start (83, 136) facing 270 for blue): rev the flywheel (at least 0.8 s, at most 3 s) -> Path 1 to (83, 110) -> shoot 4.5 s -> Path 2 to the flower (133, 68.2), turning to face the blue wall -> 2 in left, wait for the ramp, reach in, intake, back out -> Path 3 to (134, 10) -> back up 3 in -> 3 in left. Near the corner both end moves push into walls; the 1 s limit stops them.

**Far** (start (80, 9) facing 90 for blue): wait 5 s for the partner -> rev -> Path 1 to (87, 31) -> shoot 4.5 s -> Path 2 to the flower (94.3, 10.2) -> reach in, intake, back out -> Path 3 back to (87, 31) -> shoot 4.5 s -> Path 4 to (134, 18.9) -> 3 in back, 3 in left. Path 4 starts by 26 s (`PARK_BY_S`), even if the second shot is not finished.

### 6.2 Park-only autos

- `Close/Far Red/Blue Dead Auto` (`*AlliancePark.java`): follow one or two paths to the park spot and stop. No mechanisms.
- `Red Auto Dead` / `Blue Auto Dead`: drive 46 in straight ahead from wherever the robot is placed, then stop. They clear `autoEndPose`, so TeleOp starts from `TELEOP_START_*`.

### 6.3 Experimental "(expir)" autos

`ExpirAuto.java` is an engine: each auto lists steps in `route()` (`drive`, `shoot`, `intake`, `move`, `pause`, `park`) and the engine runs them with a time limit on every step, so a blocked robot moves on. A shot waits until the robot has stopped and the flywheel is at speed, then runs the feeder and intake for 3.5 s. `parkBy(seconds)` starts the park drive by that time no matter what. `maxSpeed(...)` slows a drive that ends near a wall.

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
| GP1 Y / X | Reset heading to 90 / reset pose to the TeleOp start |
| GP2 A | Flywheel on/off |
| GP2 D-pad up/down, right/left | Flywheel +5% / -5%, +1% / -1% (starts at 75% = 1875 motor RPM) |
| GP2 Y | Set the flywheel speed from the shot table for the current distance |
| GP2 B | Intake on/off |
| GP2 right trigger (all the way) | Shoot: feeder + intake |
| GP2 X (hold) | Reverse intake and feeder (unjam) |
| GP2 left trigger (hold) | Flower ramp down; let go = up |
| GP2 RB / LB (hold) | Backspin ramp up / down |
| GP2 right stick X | Turret, faster the further you push (up to 0.45 power). Stops 80 degrees left and right of the turret zero (set in auto). Wins over auto-aim while it is pushed |
| GP2 right stick button | Auto-aim on/off (starts off): the turret keeps pointing at the open CELL |
| GP2 left stick button | Forget what the camera saw, back to odometry only |
| GP2 BACK | Flywheel, intake and auto-aim off |

**Auto-aim** (`AutoAim.java`) only turns the turret; the flywheel speed is still set by hand. Odometry gives the direction to the CELL at all times. When the camera sees the CELL's AprilTags, it corrects where the CELL is, and that correction stays when the tags leave view. The open CELL is the last one the camera saw, or the one on the robot's half of the field until then. The distance readout and GP2 Y use the same CELL. Resetting the pose (GP1 X or Y) clears the correction. Without a camera the TeleOp still runs and aims from odometry only.

### `BlueTeleOp.java` ("Blue TeleOp")

Extends `RedTeleOp` and only overrides `alliance()`, so auto-aim, the distance readout and the Y button use the blue HIVE.

### `OdoAimTest.java` ("odoAimTest")

Extends `RedTeleOp` and replaces only `updateTurret()`. The turret aims at the open CELL of the chosen HIVE from odometry, with a smoothed AprilTag correction. GP2 left stick button switches the HIVE, right stick button turns the aim on or off, and right stick X turns the turret by hand while the aim is off. Unfinished: the aim starts off until `CELLS_MEASURED` is true, and the CELL aim points still need measuring.

### `IntakeTeleOp.java` ("IntakeTeleOp")

An older TeleOp that drives the wheels directly (no Pedro). GP2 B toggles the intake, right trigger runs the feeder, left trigger lowers the flower ramp, right stick turns the turret. No flywheel.

## 8. Test and tuning OpModes

| OpMode | What it is for |
|---|---|
| Turret Test (`Turrettest.java`) | Fixed-power checks with no PID. GP2 A flywheel on/off (starts at 50%), D-pad changes power, Y full power, X resets the max RPM readout, bumpers turn the turret at 0.3, B intake, right trigger feeder + intake. |
| Flywheel Tuner Data | Test 1 (A) spin-up: K, tau, noise. Test 2 (B) ball dip and the F that holds that speed. Test 3 (Y) PID check: rise, overshoot, steady error, each ball's dip and recovery. D-pad left/right picks P, I or F and the bumpers change it live. Logs to `/sdcard/FIRST/flywheel_<time>.csv`; pull them with `bash ~/code/FTC-install/pull-flywheel-logs.sh`. |
| Ramp Test | D-pad and bumpers move the flower ramp; A saves the floor, Y saves the top (files on the hub), LT tests the motion, X deletes the saved spots. |
| AprilTag Testing Red / Blue | Drive while the turret centers itself on the open HIVE CELL's 4 AprilTags. Each run is recorded to `/sdcard/FIRST/aim_<time>.csv` for tuning. |

## 9. Shared helpers

- **`FlywheelPIDF.java`**: power = F x target + P x error + I x integral + D x change, with F scaled by 12 V / battery volts. The integral only builds within 300 RPM of the target. Gains are in `RobotConfig.java`, set 2026-12-28 for the geared shooter (not checked yet). The old shooter's (P 0.000342, I 0.0004, F 0.000214) were checked on 2026-12-13: rise 0.27 s, steady error 0, each ball recovered in 0.18 s at 2700 RPM.
- **`FlowerRamp.java`**: two servos (`rampServo`, and `rampServo2` reversed) get the same position. Nothing moves at INIT; the first `update()` after START sends the ramp up. `lower()` / `raise()` set the target and `update()` moves toward it at `SPEED`.
- **`TurretAim.java`**: from the robot pose, the CELL on the robot's half of the field (`y >= 72` = far CELL), the turret angle (limited to 80 degrees left and right) and the flat distance used by the shot table. No hardware.
- **`AutoAim.java`**: the turret angle for Red/Blue TeleOp, from `TurretAim` plus the AprilTag correction (`TAG_BLEND`, `MAX_TAG_ERROR_DEG`). When the CELL is out of reach it waits at one limit. No hardware; run its `main()` on a computer to check it.
- **`HiveTags.java`**: opens `Webcam`, knows the 16 HIVE AprilTag IDs (30 to 45), finds the middle of a CELL's tag row and turns it into turret power. `isNewFrame()` says if a reading is new. Aiming speed is `AIM_*`; `CAMERA_RIGHT_IN` corrects for the camera sitting 4 cm right of the flywheel.
- **`AngleHistory.java`**: where the turret pointed when a camera frame was taken, so the tag aim does not overshoot.
- **`FlywheelStats.java`**: scores Flywheel Tuner Data's test 3.

## 10. Hardware names

These must match the Driver Hub configuration exactly, or INIT crashes. Hub and port for each are in [HARDWARE_CONFIG.md](HARDWARE_CONFIG.md).

| Name | Used by | Notes |
|---|---|---|
| `FrontLeft`, `BackLeft`, `FrontRight`, `BackRight` | `pedro/Constants.java`, `IntakeTeleOp` | Drive motors |
| `pinpoint` | `pedro/Constants.java` | goBILDA Pinpoint odometry |
| `flywheel` | autos, TeleOps, test OpModes | Shooter wheel (72 mm compliant wheel, 1:1 belt) |
| `intakemotor` | autos, TeleOps | Intake |
| `feedingmotor` | autos, TeleOps | Feeds balls into the flywheel |
| `turretmotor` | autos (zero only), TeleOps, Turret Test, AprilTag Testing | Turns the turret (see Turret zero in section 2) |
| `turretServo` | Red/Blue TeleOp | Backspin ramp (the name is historical) |
| `rampServo`, `rampServo2` | `FlowerRamp` | Flower ramp servos |
| `Webcam` | `HiveTags` | AprilTag camera |

## 11. Things to confirm on the robot

1. **Shot speed.** Autos and TeleOp start at 1875 motor RPM, 75% of what the geared shooter can reach. That speed, the gains and the one `SHOT_TABLE` row (TeleOp Y button) still need test shots.
2. **Turret geometry.** `PIVOT_FORWARD_IN`, `PIVOT_LEFT_IN` and `SHOOTER_Z_IN` in `TurretAim` are estimates. Measure them. (`TURRET_TICKS_PER_DEG` was checked 2026-12-28.)
3. **CELL positions.** Worked out from the manual's drawings; measure on a real field. Auto-aim depends on them and on `PIVOT_FORWARD_IN` whenever the tags are out of view.
4. **"(expir)" autos.** Not yet run on the robot. The 2 Tip autos finish with little time to spare.
5. **Older Close autos' end moves.** They end near a corner, so the last 3 in back and 3 in left push into walls (the 1 s limit stops them).
