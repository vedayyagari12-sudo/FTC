# FTC Code Save
This is the code for the 26-27 season for FTC Torque Tyrants ⚙️

## Useful refrences
- https://github.com/FIRST-Tech-Challenge/FtcRobotController (FTC SDK)
- https://developer.android.com/studio (Android Studio)

## Docs

- [CODE_EXPLAINED.md](doc/CODE_EXPLAINED.md): what every file does, how the autos and TeleOps work, and where to change settings.
- [PEDRO_TUNING_CHECKLIST.md](doc/PEDRO_TUNING_CHECKLIST.md): how to tune the drivetrain with Pedro AutoTune.
- [HARDWARE_CONFIG.md](doc/HARDWARE_CONFIG.md): the robot's `26season` hardware config (every motor, servo and sensor name with its hub and port).
- [field-map.svg](doc/field-map.svg): the field in inches, with the start corner (and which way the robot faces), parking, flowers and hives.

## Where things are

| Folder | What is in it |
|---|---|
| `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` | All robot code, in the folders below |
| `.../config/` | `RobotConfig`: auto start poses, hardware names, powers and flywheel numbers. `FieldMap`: the field as coordinates, with the start corner for TeleOp and the Far autos |
| `.../subsystems/` | Shared mechanism code: `AutoAim`, `TurretAim`, `ShotTable`, `TurretGuard`, `TurretMotor`, `FlywheelPIDF`, `FlowerRamp`, `HiveTags`, `AngleHistory`, `BallSensors`, `RgbLight` |
| `.../teleop/` | Red, Blue and Intake TeleOp, `RedOdoTest`, `BlueOdoTest`, `OdoAimTest` |
| `.../auto/` | The 4 full autos |
| `.../auto/park/` | The 4 park autos and Red/Blue Auto Dead |
| `.../auto/expir/` | `ExpirAuto` and the 4 experimental "(expir)" autos |
| `.../testing/` | Bench tests and tuners |
| `.../pedro/` | Pedro Pathing 3 constants and tuning OpModes |
| `doc/` | The guides above, hardware photos, flywheel logs, legal docs, media, and `pedro-visualizer/` (path files for the Pedro visualizer) |
| `archive/` | Old code kept for reference, not built: the 25-26 season OpModes and the old servo Turret Test |
| `website/` | Team website |
| `FtcRobotController/` | FTC SDK app (do not edit) |

## OpModes on the Driver Hub

| Name | File | What it does |
|---|---|---|
| Red TeleOp / Blue TeleOp | `RedTeleOp.java`, `BlueTeleOp.java` | Match TeleOp: drive, intake, flywheel (PIDF), turret, flower ramp, hood (backspin ramp). Auto-aim (gamepad 2 right stick button, starts off) keeps the turret on our CELL on the robot's half of the field: by camera while it sees the AprilTags, otherwise by odometry. Auto shot (gamepad 2 Y, starts off) sets the flywheel speed and hood for the distance from `SHOT_TABLE`, which still needs tested shots |
| Red Odo Test / Blue Odo Test | `RedOdoTest.java`, `BlueOdoTest.java` | The match TeleOps, always starting in the corner next to parking, with the robot's place on the field map and every AprilTag on the Driver Hub. For testing the aim on a real field |
| IntakeTeleOp | `IntakeTeleOp.java` | Simple drive, intake, flower ramp and turret |
| Close/Far Red/Blue Alliance 1 | `Close*Alliance1.java`, `Far*Alliance1.java` | Full autos at 75% flywheel (1875 motor RPM): shoot, reach into the flower to intake, (far: shoot again), park, then 3 in back and 3 in left. The Far autos start in the corner next to parking, like TeleOp |
| Close/Far Red/Blue Dead Auto | `*AlliancePark.java` | Park-only autos, from the same start spots |
| Red Auto Dead / Blue Auto Dead | `RedAutoDead.java`, `BlueAutoDead.java` | Drive 46 in straight ahead, then stop |
| Close Blue Alliance 1 (expir), Far Red Alliance 1 (expir) | `CloseBlueAlliance1Expir.java`, `FarRedAlliance1Expir.java` | Experimental: the paths from the team's Pedro visualizer pictures, run by `ExpirAuto` |
| Close Blue 2 Tip (expir), Close Red 2 Tip (expir) | `CloseBlue2TipExpir.java`, `CloseRed2TipExpir.java` | Experimental: 3 shots to tip the HIVE twice, two flowers, park |
| Turret Test | `Turrettest.java` | Bench test: raw flywheel power and max RPM, turret motor on the bumpers |
| Flywheel Tuner Data | `FlywheelTunerData.java` | Measures the flywheel, scores PID runs and lets you change P, I and F live |
| Hood Test | `HoodTest.java` | Finds how far down and up the hood can go, and shows the `HOOD_*` numbers to copy into `RobotConfig.java` |
| Color Test | `ColorTest.java` | Shows what every color sensor reads, to check the wiring |
| Ramp Test | `RampTest.java` | Finds the flower ramp's floor and top and saves them on the hub |
| AprilTag Testing Red / Blue | `AprilTagTestingRed.java`, `AprilTagTestingBlue.java` | Reads the HIVE AprilTags with `Webcam` (`HiveTags.java`) and centers the turret on the middle of the open CELL's tags |
| odoAimTest | `OdoAimTest.java` | Red TeleOp with the turret aiming at the practice hive from odometry + AprilTags. Unfinished: the aim starts off until the CELL positions are measured (`CELLS_MEASURED`) |
