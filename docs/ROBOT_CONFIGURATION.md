# Robot Configuration Reference

This document records the configuration described by the current repository documentation and source layout. Verify every item against the actual Driver Hub configuration and robot before a competition.

## Control system and software

- Control system: REV Control Hub / Driver Hub (verify exact hardware revision)
- FTC SDK version: Not recorded in this repository
- FTCLib version: Not pinned in this repository
- Main Java package: `org.firstinspires.ftc.teamcode.grobo`
- Hub orientation currently documented in README: Logo UP, USB RIGHT

## Drivetrain

- Type: 4-motor mecanum
- Front-left motor: `leftFMotor`
- Front-right motor: `rightFMotor`
- Back-left motor: `leftBMotor`
- Back-right motor: `rightBMotor`
- IMU hardware name: `imu`

## Mechanisms

| Component | Configured hardware name |
|---|---|
| Intake motor | `intakeMotor` |
| Box motor | `boxMotor` |
| Intake servo | `ServoIntake` |
| NECTAR flywheel | `ShooterNectar` |
| POLLEN flywheel | `ShooterPollen` |
| NECTAR feeder motor | `ServoFlowerNectar` |
| POLLEN feeder motor | `ServoFlowerPollen` |
| NECTAR pusher servo | `ServoShooterNectar` |
| POLLEN pusher servo | `ServoShooterPollen` |

## Vision

- Webcam hardware name: `Webcam 1`
- Vision implementation: `grobo/subsystems/Vision.java`
- Targeting implementation: `grobo/subsystems/Aim.java`
- Camera calibration and exposure settings: verify in `RobotConfig.java` and on the physical robot.

## Software architecture

- `grobo/GRobot.java` — shared robot object and subsystem setup.
- `grobo/RobotConfig.java` — central hardware names and tuning values.
- `grobo/subsystems/Drive.java` — mecanum drivetrain, encoders, IMU and position/heading behavior.
- `grobo/subsystems/Vision.java` — camera and AprilTag processing.
- `grobo/subsystems/Aim.java` — vision-assisted alignment.
- `grobo/subsystems/Intake.java` — intake motor and servo.
- `grobo/subsystems/Box.java` — box mechanism and presets.
- `grobo/subsystems/Shooter.java` — reusable flywheel, feeder and pusher control.
- `grobo/opmodes/GRoboTeleOp.java` — main driver-controlled OpMode.
- `grobo/opmodes/GRoboAuto.java` — autonomous example.
- `grobo/opmodes/diagnostics/` — diagnostic OpModes.

## Calibration values to verify

Record the actual values from `RobotConfig.java` when they are changed:

- Motor directions and encoder signs.
- Wheel diameter, gear ratio, ticks per revolution and distance calibration.
- Hub orientation and IMU heading sign.
- Drive speed limits, turn gains, tolerances and timeouts.
- Strafe calibration.
- Camera settings and vision tolerances.
- Intake and box motor/servo positions.
- NECTAR and POLLEN directions, RPM targets, PIDF values and servo positions.

## Configuration change history

For every hardware or calibration change, record:

- Date:
- Changed setting or hardware:
- Previous value:
- New value:
- Reason:
- Files updated:
- Verification performed:
