# FTC Code Save
This is the code for the 26-27 season for FTC Torque Tyrants ⚙️

## Useful refrences
- https://github.com/FIRST-Tech-Challenge/FtcRobotController (FTC SDK)
- https://developer.android.com/studio (Android Studio)

## Docs

- [CODE_EXPLAINED.md](CODE_EXPLAINED.md): what every file does, how the autos work, and how the turret aiming is wired in.
- [HARDWARE_CONFIG.md](HARDWARE_CONFIG.md): the robot's `26season` hardware config (every motor, servo and sensor name with its hub and port).

## Where things are

| Folder | What is in it |
|---|---|
| `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` | All robot code (OpModes below, plus `RobotConfig`, `TurretAim`, `FlowerRamp`, `FlywheelPIDF`) |
| `TeamCode/.../teamcode/pedro/` | Pedro Pathing 3 constants and tuning OpModes |
| `doc/` | Hardware photos, legal docs, media, and `pedro-visualizer/` (path files for the Pedro visualizer) |
| `archive/` | Old code kept for reference, not built: the 25-26 season OpModes, the old servo Turret Test, old IDE files |
| `website/` | Team website |
| `FtcRobotController/` | FTC SDK app (do not edit) |

## OpModes on the Driver Hub

| Name | File | What it does |
|---|---|---|
| Red TeleOp / Blue TeleOp | `RedTeleOp.java`, `BlueTeleOp.java` | Match TeleOp: drive, intake, flywheel (PIDF), turret, flower ramp, backspin ramp |
| IntakeTeleOp | `IntakeTeleOp.java` | Simple drive, intake, flower ramp and turret |
| Close/Far Red/Blue Alliance 1 | `Close*Alliance1.java`, `Far*Alliance1.java` | Full autos: shoot, intake at the flower, shoot, park |
| Close/Far Red/Blue Dead Auto | `*AlliancePark.java` | Park-only autos |
| Turret Test | `Turrettest.java` | Bench test: raw flywheel power and max RPM, turret motor on the bumpers |
| Flywheel Tuner Data | `FlywheelTunerData.java` | Measures the flywheel for the PIDF gains |
| AprilTag Testing Red / Blue | `AprilTagTestingRed.java`, `AprilTagTestingBlue.java` | Reads the HIVE AprilTags with `Webcam` (`HiveTags.java`) and centers the turret on the middle of the open CELL's tags |
| autoAimTest | `AutoAimTest.java` | Blue TeleOp (same controls) with the turret aiming itself at the open blue CELL at all times (odometry + AprilTags, see `HiveTags.java`) |
