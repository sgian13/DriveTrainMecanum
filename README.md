# DriveTrainMecanum

FTC robot-control source code for a mecanum-drive robot. The project is organised into reusable subsystems, OpModes, and a central hardware/tuning configuration.

> **Repository scope:** this repository contains the Java source package, not a complete standalone FTC Android Studio project. It must be added to an FTC SDK project before it can be built and deployed.

## Features

- Mecanum drive using encoders, FTCLib, and the REV Hub IMU.
- Encoder-based straight-line movement and heading-based turns.
- Driver-controlled TeleOp with one- or two-gamepad configuration.
- AprilTag-based vision tracking and assisted aiming for the selected alliance target.
- Intake, box mechanism, and two independent flywheel/shooter subsystems (`NECTAR` and `POLLEN`).
- Telemetry for hardware availability, heading, target information, and flywheel RPM.
- Autonomous example and diagnostic OpModes for drive, servos, and RPM testing.

## Source layout

```text
.
├── README.md
├── LICENSE
└── grobo/
    ├── GRobot.java
    ├── RobotConfig.java
    ├── opmodes/
    │   ├── GRoboTeleOp.java
    │   ├── GRoboAuto.java
    │   └── diagnostics/
    │       ├── GRoboDriveTest.java
    │       ├── GRoboServoTest.java
    │       └── RPM.java
    └── subsystems/
        ├── Aim.java
        ├── Box.java
        ├── Drive.java
        ├── Intake.java
        ├── Shooter.java
        └── Vision.java
```

### Main classes

| File | Purpose |
| --- | --- |
| `GRobot.java` | Initialises the robot subsystems and exposes them through one object. |
| `RobotConfig.java` | Central place for hardware names, motor directions, encoder signs, drive tuning, camera settings, and shooter targets. |
| `subsystems/Drive.java` | Mecanum drive, manual driving, encoder distance measurement, heading, and turn control. |
| `subsystems/Vision.java` | Camera setup, alliance-target selection, AprilTag-cluster tracking, and filtered target measurements. |
| `subsystems/Aim.java` | Uses vision measurements to align the robot with the selected target. |
| `subsystems/Intake.java` | Intake motor and intake servo control. |
| `subsystems/Box.java` | Box mechanism motor control, including encoder-position support. |
| `subsystems/Shooter.java` | Reusable flywheel, feeder motor (`flower`), and pusher-servo controller. Used for both Nectar and Pollen. |
| `opmodes/GRoboTeleOp.java` | Main driver-controlled OpMode. |
| `opmodes/GRoboAuto.java` | Example autonomous sequence. |
| `opmodes/diagnostics/` | Drive, servo-position, and flywheel-RPM test OpModes. |

## Requirements

- An FTC SDK Android Studio project with the `TeamCode` module.
- FTCLib available to the `TeamCode` module. The drive code imports `com.arcrobotics.ftclib.drivebase.MecanumDrive` and `com.arcrobotics.ftclib.hardware.motors.Motor`.
- An FTC SDK/game-library version that provides the vision APIs used by this code, including `VisionPortal`, `AprilTagProcessor`, `AprilTagClusterDetection`, and `AprilTagGameDatabase`.
- The robot hardware configured with the exact device names listed below.

Because this repository does not include Gradle build files or pin dependency versions, use versions compatible with your team's FTC SDK project.

## Add the code to an FTC project

1. Open your FTC SDK project in Android Studio.
2. Copy the complete `grobo/` directory into:

   `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/grobo/`

3. Keep the directory structure unchanged so that it matches the Java package declarations.
4. Add a compatible FTCLib dependency to `TeamCode` if it is not already present.
5. Check every hardware name and orientation in the Driver Hub configuration and in `RobotConfig.java`.
6. Build the project, then use the diagnostic OpModes to verify motor directions, encoder signs, and servo positions before running the competition OpModes.

## Hardware configuration

Names are case-sensitive and must match the Robot Configuration in the Driver Hub.

| Device | Configured name |
| --- | --- |
| Front-left drive motor | `leftFMotor` |
| Front-right drive motor | `rightFMotor` |
| Back-left drive motor | `leftBMotor` |
| Back-right drive motor | `rightBMotor` |
| Intake motor | `intakeMotor` |
| Box motor | `boxMotor` |
| Nectar flywheel | `ShooterNectar` |
| Pollen flywheel | `ShooterPollen` |
| Nectar feeder motor | `ServoFlowerNectar` |
| Pollen feeder motor | `ServoFlowerPollen` |
| Nectar pusher servo | `ServoShooterNectar` |
| Pollen pusher servo | `ServoShooterPollen` |
| Intake servo | `ServoIntake` |
| Webcam | `Webcam 1` |
| REV Hub IMU | `imu` |

The drive motors and IMU are required by the current `Drive` implementation. The intake, box, shooter devices, and webcam are retrieved with optional lookups and can report as unavailable when not configured.

**REV Hub orientation configured in code:** Logo facing `UP`, USB facing `RIGHT`. Change `HUB_LOGO` and `HUB_USB` in `RobotConfig.java` if the physical installation differs.

## TeleOp controls

`SINGLE_GAMEPAD` is `false` by default, so the default setup uses two gamepads. Alliance selection is done before START with Gamepad 1: D-pad Left selects Blue and D-pad Right selects Red.

### Gamepad 1 — driver

| Control | Action |
| --- | --- |
| Left stick | Robot translation (forward/back and strafe) |
| Right stick X | Rotation |
| Hold Left Bumper | Slow precision driving |
| Hold Right Bumper | Vision-assisted aiming |
| B | Toggle intake inward |
| A | Toggle intake outward |
| X | Set intake servo active |
| Y | Return intake servo to rest |

### Gamepad 2 — mechanisms

| Control | Action |
| --- | --- |
| D-pad Up / Down | Move the box mechanism |
| Y / X | Toggle Nectar / Pollen flywheel |
| Hold B / A | Manually move Nectar / Pollen pusher servo |
| Hold Left / Right Trigger | Manually run Nectar / Pollen feeder motor |

In two-gamepad mode, the feeder and pusher are controlled separately by Gamepad 2. In one-gamepad mode (`SINGLE_GAMEPAD = true`), Gamepad 1 controls the mechanisms: D-pad Up/Down moves the box, Y/X toggles the two flywheels, and holding Right Trigger fires from any running flywheel. The intake-servo buttons are not available in one-gamepad mode.

`FIRE_ONLY_WHEN_READY` is enabled in `RobotConfig.java`; the normal `fire()` method therefore waits until the selected flywheel is within the configured RPM tolerance. Manual diagnostic controls should be treated separately from this normal firing path.

## Autonomous and diagnostics

- **`GRoboFTC - Auto`** (`GRoboAuto.java`): example sequence using `driveCm()` and turn methods. Its distances and turns are demonstration values; adapt and test them for your robot and field.
- **`GRoboFTCTest - Drive`** (`GRoboDriveTest.java`): checks encoder directions, distance movement, turns, heading, and encoder reset.
- **`GRoboFTCTest - Servo Positions`** (`GRoboServoTest.java`): adjusts the Nectar and Pollen pusher-servo positions for calibration.
- **`RPM - RPM Tester`** (`RPM.java`): diagnostic flywheel test. The current program addresses the `ShooterPollen` motor by name.

## Using the robot helper

Inside a `LinearOpMode`, create the shared robot object once:

```java
GRobot robot = new GRobot(this);

// Examples
robot.drive.driveCm(50);
robot.drive.turnDeg(90);
robot.nectar.spinUp();
robot.intake.in();

// At the end of the OpMode
robot.stopAll();
robot.vision.close();
```

See the existing OpModes for the correct FTC lifecycle, including INIT, START, and STOP handling.

## Configuration and calibration

Make robot-specific adjustments in `grobo/RobotConfig.java` rather than scattering constants through the subsystems. In particular, verify:

- Drive motor directions and `ENC_SIGN` for all four encoders.
- Wheel diameter, gear ratio, calibration factor, and `TICKS_PER_REV`.
- IMU hub orientation and heading correction sign.
- Drive speed limits, acceleration, turn gains, tolerances, and timeouts.
- Webcam name, exposure, gain, alliance selection, and aiming tolerances.
- Intake/box motor directions, servo positions, flywheel directions, RPM targets, and PIDF values.

Test changes with the robot securely supported and the drive wheels clear of the floor before testing movement on the ground. Keep people clear of moving mechanisms, and verify motor/servo directions at low power before full operation.

## License

This project is released under the MIT License. See [LICENSE](LICENSE) for the full text.
