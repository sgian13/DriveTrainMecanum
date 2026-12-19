package org.firstinspires.ftc.teamcode.grobo.opmodes.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Motor RPM Control", group = "GRoboFTC")
public class GRoboNectarPeak extends LinearOpMode {

    private DcMotor motor;

    // Encoder settings για REV HD Hex 40:1
    private static final double TICKS_PER_REV = 28.0;

    // Χρονόμετρο μέτρησης
    private ElapsedTime timer = new ElapsedTime();

    private int lastPosition = 0;
    private double lastTime = 0;

    private double rpm = 0;

    @Override
    public void runOpMode() {

        // Σύνδεση μοτέρ
        motor = hardwareMap.get(DcMotor.class, "ShooterNectar");
        motor.setDirection(DcMotorSimple.Direction.REVERSE);

        // Ρύθμιση encoder
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        motor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        telemetry.addData("Status", "Ready");
        telemetry.update();

        waitForStart();

        timer.reset();

        lastPosition = motor.getCurrentPosition();
        lastTime = timer.seconds();

        while (opModeIsActive()) {

            // X: Ενεργοποίηση μοτέρ
            if (gamepad1.x) {
                motor.setPower(1.0);
            }

            // B: Απενεργοποίηση μοτέρ
            if (gamepad1.b) {
                motor.setPower(0);
            }

            // Ανάγνωση encoder
            int currentPosition = motor.getCurrentPosition();

            double currentTime = timer.seconds();

            double elapsedTime = currentTime - lastTime;

            // Υπολογισμός RPM κάθε 100ms
            if (elapsedTime >= 0.1) {

                int ticks = currentPosition - lastPosition;

                rpm = Math.abs(ticks) / TICKS_PER_REV
                        / elapsedTime * 60.0;

                lastPosition = currentPosition;
                lastTime = currentTime;
            }

            // Εμφάνιση δεδομένων
            telemetry.addData("Motor Power", motor.getPower());
            telemetry.addData("Encoder", currentPosition);
            telemetry.addData("RPM", "%.2f", rpm);
            telemetry.addData("Motor Status",
                    motor.getPower() > 0 ? "ON" : "OFF");

            telemetry.update();
        }

        // Ασφάλεια
        motor.setPower(0);
    }
}
