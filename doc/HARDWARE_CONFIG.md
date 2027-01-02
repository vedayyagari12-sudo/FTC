# Hardware config: `26season`

The robot configuration that is active on the Driver Station, copied from the "Active Configuration" screen (photos in [`doc/hardware/`](hardware/), taken 2026-12-12). Code must use these names exactly: they are case-sensitive, and a name that isn't in the config makes `hardwareMap.get(...)` throw at INIT.

## Control Hub

| Kind | Port | Name | Type |
|---|---|---|---|
| Motor | 0 | `BackLeft` | goBILDA 5202/3/4 series |
| Motor | 1 | `BackRight` | goBILDA 5202/3/4 series |
| Motor | 2 | `FrontLeft` | goBILDA 5202/3/4 series |
| Motor | 3 | `FrontRight` | goBILDA 5202/3/4 series |
| Servo | 0 | `rampServo2` | Servo |
| I2C bus 2 | 0 | `pinpoint` | goBILDA Pinpoint Odometry Computer |

## Expansion Hub 2

| Kind | Port | Name | Type |
|---|---|---|---|
| Motor | 0 | `turretmotor` | goBILDA 5202/3/4 series |
| Motor | 1 | `feedingmotor` | goBILDA 5202/3/4 series |
| Motor | 2 | `flywheel` | goBILDA 5202/3/4 series |
| Motor | 3 | `intakemotor` | goBILDA 5202/3/4 series |
| Servo | 0 | `rampServo` | Servo |
| Servo | 1 | `turretServo` | Servo |

## USB

| Name | Type |
|---|---|
| `Webcam` | Arducam OV9782 global shutter webcam (1280x800 sensor, used at 640x480). Only `HiveTags.java` opens it, to read the HIVE AprilTags; the robot still localizes with the Pinpoint odometry. |

## Changes from the November config

- Added `turretmotor` (Expansion motor 0) and `rampServo2` (Control Hub servo 0).
- `Intakeservo` is gone: the intake is the `intakemotor` alone.
- `feedingmotor` moved to port 1, `flywheel` to port 2, `intakemotor` to port 3 (names are what the code uses, so ports do not matter to it).
- `pinpoint` is on I2C bus 2. `imu` does not appear in the photos (nothing uses it).
- `turretServo` now moves the shooting backspin ramp up and down (Red/Blue TeleOp, gamepad 2 bumpers). Keep its type as `Servo`: the TeleOps stop with an error at INIT if it is set to a continuous servo. The turret turns on `turretmotor`.

## Who uses what

| Name | Used by |
|---|---|
| `FrontLeft`, `FrontRight`, `BackLeft`, `BackRight` | `pedro/Constants.java` (every OpMode that uses Pedro), `IntakeTeleOp` |
| `pinpoint` | `pedro/Constants.java` |
| `flywheel` | the four full autos, `Turrettest`, `RedTeleOp`, `BlueTeleOp`, `FlywheelTunerData` |
| `intakemotor` | the four full autos, `Turrettest`, `RedTeleOp`, `IntakeTeleOp`, `FlywheelTunerData` |
| `feedingmotor` | the four full autos, `Turrettest`, `RedTeleOp`, `IntakeTeleOp` (right trigger), `FlywheelTunerData` |
| `turretmotor` | `RedTeleOp`, `BlueTeleOp`, `IntakeTeleOp`, `Turrettest`, AprilTag Testing and every auto (power control; the autos zero the encoder at INIT, see `TurretMotor.java`, limits `TURRET_MAX_LEFT_DEG` / `TURRET_MAX_RIGHT_DEG` in `RobotConfig.java`) |
| `turretServo` | `RedTeleOp`, `BlueTeleOp`, `RedOdoTest`, `BlueOdoTest`, `OdoAimTest`, `HoodTest` (hood = backspin ramp, `HOOD_*` and `SHOT_TABLE` in `RobotConfig.java`) |
| `rampServo`, `rampServo2` | `FlowerRamp.java` (rampServo2 is reversed so the two turn opposite ways; the TeleOps and autos use it) |
| `Webcam` | `HiveTags.java` (`RedTeleOp`, `BlueTeleOp`, `RedOdoTest`, `BlueOdoTest`, `OdoAimTest`, AprilTag Testing Red/Blue). Red and Blue TeleOp and their Odo Tests still run without it |

Every OpMode in `TeamCode` asks only for names in this config, and reads them from `RobotConfig.java` (the drive motors and `pinpoint` are also named in `pedro/Constants.java`).

## Photos

![Expansion Hub 2 and the top of the Control Hub](hardware/26season-expansion-hub-2026-12.jpg)

![Control Hub motors, servo, I2C and webcam](hardware/26season-control-hub-2026-12.jpg)
