# DriveTrainMecanum

FTC robot-control source code for the GRoboDivers mecanum-drive robot. The code is organised into reusable subsystems, OpModes, and a central hardware and tuning configuration.

> **Repository scope:** this repository contains the `grobo/` Java source package, not a complete standalone FTC Android Studio project. Add it to an FTC SDK project before building and deploying it.

## Features

- Four-motor mecanum drivetrain using FTCLib motors, encoders, and the REV Hub IMU.
- Robot-centric (POV) and field-centric (FOV) manual driving.
- Encoder-based odometry with an `x/y` position estimate and IMU heading.
- HOME position storage and automatic position/heading correction while driving.
- AprilTag-cluster detection for the selected alliance's scoring CELL.
- Vision-assisted aiming using target bearing, range, and yaw.
- Intake motor and position-controlled intake servo.
- Encoder-controlled box mechanism with three preset heights.
- Two independent flywheel systems: NECTAR and POLLEN. Each has its own flywheel, feeder motor, and pusher servo.
- One-gamepad and two-gamepad control layouts.
- Autonomous example and diagnostic OpModes.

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
    │       ├── GRoboHomeTest.java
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

| File | Responsibility |
| --- | --- |
| `GRobot.java` | Creates and exposes the robot's subsystems through one shared object. |
| `RobotConfig.java` | Central configuration for hardware names, motor directions, encoder signs, drive tuning, camera settings, mechanism positions, and shooter targets. |
| `subsystems/Drive.java` | Mecanum driving, POV/FOV modes, encoder odometry, IMU heading, HOME position storage/hold, distance movement, and turns. |
| `subsystems/Vision.java` | Camera and AprilTag processing, alliance selection, scoring-CELL detection, and filtered target measurements. |
| `subsystems/Aim.java` | Uses vision measurements to assist alignment with the selected scoring CELL. |
| `subsystems/Intake.java` | Intake motor and intake-servo control. |
| `subsystems/Box.java` | Box motor control, encoder position, and preset-height movement. |
| `subsystems/Shooter.java` | Reusable flywheel, feeder motor (called `flower` in the code), and pusher-servo controller. Instantiated separately for NECTAR and POLLEN. |
| `opmodes/GRoboTeleOp.java` | Main driver-controlled OpMode. |
| `opmodes/GRoboAuto.java` | Example autonomous sequence. |
| `opmodes/diagnostics/` | Drive, HOME/strafe, servo-position, and flywheel diagnostic OpModes. |

## Requirements

- An FTC SDK Android Studio project with the `TeamCode` module.
- FTCLib available to the `TeamCode` module. The drive code uses `MecanumDrive` and FTCLib `Motor`.
- An FTC SDK / Vision library version that provides the vision APIs used by the source, including `VisionPortal`, `AprilTagProcessor`, `AprilTagClusterDetection`, and `AprilTagGameDatabase`.
- A robot configuration containing the hardware names listed below.

This repository does not include Gradle build files or pin dependency versions. Use versions compatible with your FTC SDK project and the vision APIs used by the code.

## Add the code to an FTC project

1. Open your FTC SDK project in Android Studio.
2. Copy the complete `grobo/` directory into:
   `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/grobo/`
3. Keep the directory structure and Java package declarations unchanged.
4. Add a compatible FTCLib dependency to `TeamCode`, if it is not already included.
5. Configure the robot hardware using the exact, case-sensitive names below.
6. Build the project and resolve any SDK/dependency compatibility issues.
7. Before driving on the field, use the diagnostic OpModes to verify motor directions, encoder signs, IMU orientation, and servo positions.

## Hardware configuration

Names are case-sensitive and must match the Driver Hub Robot Configuration.

| Device | Configured name |
| --- | --- |
| Front-left drive motor | `leftFMotor` |
| Front-right drive motor | `rightFMotor` |
| Back-left drive motor | `leftBMotor` |
| Back-right drive motor | `rightBMotor` |
| Intake motor | `intakeMotor` |
| Box motor | `boxMotor` |
| NECTAR flywheel | `ShooterNectar` |
| POLLEN flywheel | `ShooterPollen` |
| NECTAR feeder motor | `ServoFlowerNectar` |
| POLLEN feeder motor | `ServoFlowerPollen` |
| NECTAR pusher servo | `ServoShooterNectar` |
| POLLEN pusher servo | `ServoShooterPollen` |
| Intake servo | `ServoIntake` |
| Webcam | `Webcam 1` |
| REV Hub IMU | `imu` |

The drivetrain motors and IMU are required by the `Drive` subsystem. Other mechanisms and the webcam are looked up separately and may report as unavailable if they are not configured.

**REV Hub orientation in `RobotConfig.java`:** Logo facing `UP`, USB facing `RIGHT`. If the physical Hub installation is different, update `HUB_LOGO` and `HUB_USB` before testing heading or odometry.

## TeleOp controls

`SINGLE_GAMEPAD` is `false` by default, so the default configuration uses two gamepads.

### Before START

- Gamepad 1 D-pad Left selects the Blue alliance.
- Gamepad 1 D-pad Right selects the Red alliance.

### Gamepad 1 — driver

| Control | Action |
| --- | --- |
| Left stick | Forward/backward movement and strafing |
| Right stick X | Rotation |
| Hold Left Bumper | Slow precision driving |
| Hold Right Bumper | Vision-assisted aiming (when HOME is off) |
| D-pad Left | Select POV (robot-centric) driving |
| D-pad Right | Select FOV (field-centric) driving |
| START | Toggle HOME position hold on/off |
| BACK | Save the current position and heading as the new HOME, then enable HOME hold |
| B | Toggle intake inward |
| A | Toggle intake outward |
| X | Set intake servo to its active position (two-gamepad mode) |
| Y | Return intake servo to its rest position (two-gamepad mode) |

**POV vs FOV:** POV makes the sticks control movement relative to the robot's current facing direction. FOV makes movement relative to the field direction established when the OpMode starts.

**HOME:** START enables or disables correction toward the stored HOME position while the driver can continue to drive. BACK stores the current position and heading as a new HOME and enables the correction.

### Gamepad 2 — mechanisms (two-gamepad mode)

| Control | Action |
| --- | --- |
| D-pad Down | Move box to bottom preset |
| D-pad Right | Move box to middle preset (35 cm) |
| D-pad Up | Move box to top preset (70 cm) |
| Hold Left Bumper | Manually raise the box |
| Hold Right Bumper | Manually lower the box |
| Y | Toggle NECTAR flywheel |
| X | Toggle POLLEN flywheel |
| Hold B | Manually activate NECTAR pusher servo |
| Hold A | Manually activate POLLEN pusher servo |
| Hold Left Trigger | Run NECTAR feeder motor |
| Hold Right Trigger | Run POLLEN feeder motor |

In two-gamepad mode, the intake motor and intake-servo controls remain on Gamepad 1. The box, flywheels, feeders, and shooter pusher servos are controlled by Gamepad 2.

### One-gamepad mode

Set `SINGLE_GAMEPAD = true` in `RobotConfig.java` to use Gamepad 1 for both driving and mechanisms.

| Control | Action |
| --- | --- |
| D-pad Down | Move box to bottom preset |
| D-pad Up | Move box to top preset; hold Left Bumper with Up for the middle preset |
| Y | Toggle NECTAR flywheel |
| X | Toggle POLLEN flywheel |
| Hold Right Trigger | Fire using each flywheel that is currently running |

The intake servo buttons are unavailable in one-gamepad mode because X/Y are assigned to the flywheels. Manual box movement and separate manual feeder/pusher controls are part of the two-gamepad layout.

### Shooter readiness

`FIRE_ONLY_WHEN_READY` is enabled by default. The normal `fire()` path waits until the selected flywheel is within the configured RPM tolerance before firing. Manual diagnostic controls are separate from this readiness-controlled firing path.

## Autonomous

- **`GRoboFTC - Auto`** (`GRoboAuto.java`) is an example sequence using `driveCm()`, `turnDeg()`, and `turnToHeading()`.
- Its distances and turns are demonstration values, not a competition-ready autonomous routine. Adapt, calibrate, and test the sequence for the actual robot and field.

## Diagnostics

| OpMode | Purpose |
| --- | --- |
| `GRoboFTCTest - Drive` | Checks drive encoders, IMU heading, distance movement, turns, and encoder reset. |
| `GRoboFTCTest - Servo Positions` | Adjusts NECTAR and POLLEN pusher-servo positions for calibration. |
| `RPM - RPM Tester` | Standalone flywheel diagnostic for measuring RPM, spin-up, and recovery after a shot. It uses its own test motor configuration; check the motor name in `RPM.java` before running it. |
| `GRoboFTCTest - Home/Strafe` | Intended to test strafe odometry and HOME return. **Current source issue:** this file imports `DriveNew`, but the repository currently contains `Drive.java` and no `DriveNew.java`. It must be updated to use the current Drive implementation (or the missing class must be added) before the project can compile with this diagnostic included. |

## Using the robot helper

Inside a `LinearOpMode`, create the shared robot object once:

```java
GRobot robot = new GRobot(this);

// Drive
robot.drive.driveCm(50);
robot.drive.turnDeg(90);

// Mechanisms
robot.nectar.spinUp();
robot.intake.in();

// Stop mechanisms at the end of the OpMode
robot.stopAll();
robot.vision.close();
```

See the existing OpModes for the FTC lifecycle, including INIT, START, and STOP handling.

## Configuration and calibration

Make robot-specific adjustments in `grobo/RobotConfig.java` rather than scattering constants through the subsystems. Verify at least:

- Drive motor directions and `ENC_SIGN` values for all four encoders.
- Wheel diameter, gear ratio, calibration factor, and `TICKS_PER_REV`.
- IMU Hub orientation and heading correction sign.
- Drive speed limits, acceleration, turn gains, tolerances, and timeouts.
- Strafe encoder sign and strafe distance calibration.
- Webcam name, exposure, gain, alliance selection, and aiming tolerances.
- Intake and box motor directions, servo positions, and box encoder calibration.
- NECTAR/POLLEN flywheel directions, RPM targets, feeder settings, pusher-servo positions, and PIDF values.

Test the robot with the drive wheels clear of the floor when checking motor directions. Keep people clear of moving mechanisms, begin with low power, and verify all motor and servo directions before full-speed operation.

## License

This project is released under the MIT License. See [LICENSE](LICENSE) for the full text.


## Development history

The repository includes a lightweight FTC development-history system:

- [CHANGELOG](CHANGELOG.md) — meaningful code changes, reasons, fixes and releases.
- [Testing Log](docs/TESTING_LOG.md) — Android Studio build results and physical robot test results.
- [Robot Configuration](docs/ROBOT_CONFIGURATION.md) — hardware names, architecture and calibration reference.
- [Code Change Workflow](docs/CHANGE_WORKFLOW.md) — the recommended process for editing in Android Studio and uploading through GitHub.

For every meaningful change, use a descriptive commit message and update the changelog. Record physical tests separately; a successful build does not prove that the robot behavior is correct.
