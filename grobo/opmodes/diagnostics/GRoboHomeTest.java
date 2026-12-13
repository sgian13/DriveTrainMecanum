package org.firstinspires.ftc.teamcode.grobo.opmodes.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.grobo.subsystems.DriveNew;

/*
 * ΤΕΣΤ STRAFE + ΕΠΙΣΤΡΟΦΗ ΣΤΗΝ ΙΔΙΑ ΘΕΣΗ (HOME)
 * =================================================
 * Το ρομπότ μετράει τη θέση του (x/y από encoders + γωνία από IMU).
 * Όπου και να το σπρώξετε με το χέρι, όταν πατάτε START γυρνάει ΜΟΝΟ ΤΟΥ
 * πίσω — ίδια θέση Χ και ίδια κατεύθυνση.
 *
 * ΚΟΥΜΠΙΑ (gamepad1):
 *   BACK                 αποθηκεύει την ΤΩΡΙΝΗ θέση ως HOME
 *   START                ενεργοποιεί/απενεργοποιεί το κράτημα στο HOME
 *   A / B                20 cm μπροστά / πίσω
 *   X / Y                20 cm ΔΕΞΙΑ / ΑΡΙΣΤΕΡΑ
 *   DPAD ↑               μηδενισμός encoders + θέσης οδομετρίας
 */
@TeleOp(name = "GRoboFTCTest - Home/Strafe", group = "GRoboFTCTest")
public class GRoboHomeTest extends LinearOpMode {

    static final double TEST_CM = 20;

    @Override
    public void runOpMode() {
        // Χρησιμοποιούμε το DriveNew, επειδή το υπάρχον GRobot.drive είναι τύπου Drive
        // και δεν διαθέτει τις μεθόδους οδομετρίας / HOME που απαιτεί αυτό το test.
        DriveNew drive = new DriveNew(this);
        boolean lastStart = false;
        boolean lastBack = false;
        boolean lastDpadUp = false;
        boolean holdHome = false;

        // ----- INIT: η θέση εκκίνησης γίνεται αυτόματα το αρχικό HOME -----
        while (opModeInInit()) {
            drive.updatePose();
            telemetry.addData("Θέση x / y", "%.1f / %.1f cm", drive.xCm(), drive.yCm());
            telemetry.addData("Γωνία", "%.1f°", drive.heading());
            telemetry.addLine("Τοποθετήστε το ρομπότ. Μετά το INIT η θέση γίνεται HOME.");
            telemetry.update();
            sleep(20);
        }
        drive.setHomeToCurrent();
        telemetry.speak("home set");

        while (opModeIsActive()) {
            drive.updatePose();

            // BACK = νέα HOME στην τωρινή θέση (μόνο στο πάτημα, όχι κάθε loop)
            boolean back = gamepad1.back;
            if (back && !lastBack) {
                drive.setHomeToCurrent();
                gamepad1.rumble(200);
                telemetry.speak("home set");
            }
            lastBack = back;

            // START: πάτημα = εναλλαγή ON/OFF κρατήματος.
            boolean start = gamepad1.start;
            if (start && !lastStart) holdHome = !holdHome;
            lastStart = start;
            boolean returning = start || holdHome;

            boolean arrived = false;
            if (returning) {
                arrived = drive.stepHome();
            } else if (gamepad1.a) {
                drive.driveCm(TEST_CM);
            } else if (gamepad1.b) {
                drive.driveCm(-TEST_CM);
            } else if (gamepad1.x) {
                drive.strafeCm(TEST_CM);
            } else if (gamepad1.y) {
                drive.strafeCm(-TEST_CM);
            } else {
                drive.driveManual(gamepad1);
            }

            // DPAD UP = reset μόνο στο πάτημα
            boolean dpadUp = gamepad1.dpad_up;
            if (dpadUp && !lastDpadUp) {
                drive.resetEncoders();
                drive.resetHeading();
                drive.setHomeToCurrent();
            }
            lastDpadUp = dpadUp;

            telemetry.addData("Θέση x / y", "%.1f / %.1f cm", drive.xCm(), drive.yCm());
            telemetry.addData("HOME x / y", "%.1f / %.1f cm", drive.homeX(), drive.homeY());
            telemetry.addData("Απόσταση από HOME", "%.1f cm", drive.homeDistCm());
            telemetry.addData("Γωνία / HOME γωνία", "%.1f° / %.1f°", drive.heading(), drive.homeDeg());
            telemetry.addLine(returning
                    ? (arrived ? ">>> ΣΤΗ ΘΕΣΗ HOME <<<" : "ΕΠΙΣΤΡΟΦΗ ΣΤΟ HOME...")
                    : "Οδήγηση χειροκίνητα (sticks)");
            telemetry.addLine("BACK = HOME εδώ · START = κράτημα HOME · X/Y = strafe 20 cm · A/B = 20 cm μπρος/πίσω");
            telemetry.update();
        }
        drive.stop();
    }
}
