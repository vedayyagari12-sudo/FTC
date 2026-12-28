# FTC Code Save
This is the code for the 26-27 season for FTC Torque Tyrants ⚙️

## Useful refrences
- https://github.com/FIRST-Tech-Challenge/FtcRobotController (FTC SDK)
- https://developer.android.com/studio (Android Studio)

## Docs

- [CODE_EXPLAINED.md](doc/CODE_EXPLAINED.md): what every file does, how the autos and TeleOps work, and where to change settings.
- [PEDRO_TUNING_CHECKLIST.md](doc/PEDRO_TUNING_CHECKLIST.md): how to tune the drivetrain with Pedro AutoTune.
- [HARDWARE_CONFIG.md](doc/HARDWARE_CONFIG.md): the robot's `26season` hardware config (every motor, servo and sensor name with its hub and port).

## Where things are

| Folder | What is in it |
|---|---|
| `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` | All robot code, in the folders below |
| `.../config/` | `RobotConfig`: start poses, hardware names, powers and flywheel numbers |
| `.../subsystems/` | Shared mechanism code: `TurretAim`, `FlywheelPIDF`, `FlowerRamp`, `HiveTags` |
| `.../teleop/` | Red, Blue and Intake TeleOp, `AutoAimTest`, `OdoAimTest` |
| `.../auto/` | The 4 full autos |
| `.../auto/park/` | The 4 park autos and Red/Blue Auto Dead |
| `.../auto/expir/` | `ExpirAuto` and the 4 experimental "(expir)" autos |
| `.../testing/` | Bench tests and tuners |
| `.../pedro/` | Pedro Pathing 3 constants and tuning OpModes |
| `doc/` | The guides above, hardware photos, flywheel logs, legal docs, media, and `pedro-visualizer/` (path files for the Pedro visualizer) |
| `archive/` | Old code kept for reference, not built: the 25-26 season OpModes and the old servo Turret Test |
| `website/` | Team website |
| `FtcRobotController/` | FTC SDK app (do not edit) |

## Upload to the robot

Android Studio works as usual. On Linux: `./upload.sh` with the Control Hub on USB-C, or `./upload.sh wifi` on its Wi-Fi.

## OpModes on the Driver Hub

| Name | File | What it does |
|---|---|---|
| Red TeleOp / Blue TeleOp | `RedTeleOp.java`, `BlueTeleOp.java` | Match TeleOp: drive, intake, flywheel (PIDF), turret, flower ramp, backspin ramp |
| IntakeTeleOp | `IntakeTeleOp.java` | Simple drive, intake, flower ramp and turret |
| Close/Far Red/Blue Alliance 1 | `Close*Alliance1.java`, `Far*Alliance1.java` | Full autos at 75% flywheel (1875 motor RPM): shoot, reach into the flower to intake, (far: shoot again), park, then 3 in back and 3 in left |
| Close/Far Red/Blue Dead Auto | `*AlliancePark.java` | Park-only autos |
| Red Auto Dead / Blue Auto Dead | `RedAutoDead.java`, `BlueAutoDead.java` | Drive 46 in straight ahead, then stop |
| Close Blue Alliance 1 (expir), Far Red Alliance 1 (expir) | `CloseBlueAlliance1Expir.java`, `FarRedAlliance1Expir.java` | Experimental: the paths from the team's Pedro visualizer pictures, run by `ExpirAuto` |
| Close Blue 2 Tip (expir), Close Red 2 Tip (expir) | `CloseBlue2TipExpir.java`, `CloseRed2TipExpir.java` | Experimental: 3 shots to tip the HIVE twice, two flowers, park |
| Turret Test | `Turrettest.java` | Bench test: raw flywheel power and max RPM, turret motor on the bumpers |
| Flywheel Tuner Data | `FlywheelTunerData.java` | Measures the flywheel, scores PID runs and lets you change P, I and F live |
| Ramp Test | `RampTest.java` | Finds the flower ramp's floor and top and saves them on the hub |
| AprilTag Testing Red / Blue | `AprilTagTestingRed.java`, `AprilTagTestingBlue.java` | Reads the HIVE AprilTags with `Webcam` (`HiveTags.java`) and centers the turret on the middle of the open CELL's tags |
| autoAimTest | `AutoAimTest.java` | Blue TeleOp (same controls) with the turret aiming itself at the open blue CELL at all times (odometry + AprilTags, see `HiveTags.java`) |
| odoAimTest | `OdoAimTest.java` | Red TeleOp with the turret aiming at the chosen HIVE from odometry + AprilTags. Unfinished: the aim stays off until `TICKS_PER_DEG` is measured |
