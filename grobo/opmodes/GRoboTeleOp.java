package org.firstinspires.ftc.teamcode.grobo.opmodes;

import static org.firstinspires.ftc.teamcode.grobo.RobotConfig.INTAKE_SERVO_ACTIVE_DEG;
import static org.firstinspires.ftc.teamcode.grobo.RobotConfig.INTAKE_SERVO_REST_DEG;
import static org.firstinspires.ftc.teamcode.grobo.RobotConfig.INTAKE_SERVO_START_DEG;
import static org.firstinspires.ftc.teamcode.grobo.RobotConfig.SINGLE_GAMEPAD;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.grobo.GRobot;
import org.firstinspires.ftc.teamcode.grobo.subsystems.Drive;

/*
 * TELEOP ΑΓΩΝΑ: ένα ή δύο χειριστήρια (SINGLE_GAMEPAD στο RobotConfig)
 *
 * INIT (gamepad1): DPAD ← ΜΠΛΕ, DPAD → ΚΟΚΚΙΝΗ
 *
 * Φωνή Driver Hub: "target found" = βλέπει CELL με αναμμένο flywheel,
 *                  "shoot"        = σημαδεμένο, έτοιμο για βολή
 *
 * Τα RPM των flywheels εμφανίζονται ΣΥΝΕΧΩΣ στην κορυφή της οθόνης
 * (και στο INIT και στο RUN), ακόμα κι όταν τα flywheels είναι σβηστά.
 *
 * ===== HOME (επιστροφή στην ίδια θέση) — ΠΑΡΑΛΛΗΛΑ με την οδήγηση =====
 *   START (πάτα)    ON/OFF κράτημα HOME. Όταν είναι ON, η οδήγηση ΔΕΝ κλείνει:
 *                   η διόρθωση προς την αποθηκευμένη θέση + κατεύθυνση μπαίνει
 *                   ΠΑΝΩ στην εντολή του οδηγού. Αν σε στουκάρουν, το ρομπότ
 *                   ξαναβρίσκει μόνο του τη θέση του (όσο πιο αργά οδηγείς,
 *                   τόσο πιο δυνατή η διόρθωση· με τέρμα stick μπαίνει με 35%).
 *   BACK  (πάτα)    αποθηκεύει την ΤΩΡΙΝΗ θέση/κατεύθυνση ως HOME και ενεργοποιεί το κράτημα.
 *   Για να το σβήσεις: START -> OFF.
 *
 * ===== ΕΝΑ ΧΕΙΡΙΣΤΗΡΙΟ (SINGLE_GAMEPAD = true): όλα τα υπόλοιπα στο gamepad 1 =====
 *   Αριστερό stick  κίνηση
 *   Δεξί stick      στροφή
 *   LB (κράτα)      αργή κίνηση ακρίβεια
 *   RB (κράτα)      σημάδεμα στο CELL
 *   RT (κράτα)      βολή από όπου flywheel είναι αναμμένο
 *   B / A           intake μέσα / έξω (ON/OFF με πάτημα)
 *   Y               flywheel NECTAR ON/OFF
 *   X               flywheel POLLEN ON/OFF
 *   DPAD ← / →      τρόπος οδήγησης: ← POV (σαν το ρομπότ) / → FOV (σαν το γήπεδο)
 *   DPAD ↓ / ↑      box θέση 0 (κάτω) / 2 (πάνω)
 *   LB + DPAD ↑     box θέση 1 (μέση)
 *   Σειρά βολής: Y (ή X) -> "target found" -> κράτα RB -> "shoot" -> RT
 *   (το servo intake ΔΕΝ έχει κουμπί σε αυτή τη λειτουργία)
 *
 * ===== ΔΥΟ ΧΕΙΡΙΣΤΗΡΙΑ (SINGLE_GAMEPAD = false) =====
 * GAMEPAD 1 - ΟΔΗΓΟΣ
 *   Αριστερό stick  κίνηση
 *   Δεξί stick      στροφή
 *   LB (κράτα)      αργή κίνηση ακρίβεια
 *   RB (κράτα)      σημάδεμα στο CELL (δόνηση όταν σημαδέψει)
 *   B               intake μέσα ON/OFF
 *   A               intake έξω ON/OFF
 *   X               servo intake ON (ενεργό/κατεβασμένο)
 *   Y               servo intake OFF (ηρεμία)
 *   DPAD ← / →      τρόπος οδήγησης: ← POV (σαν το ρομπότ) / → FOV (σαν το γήπεδο)
 *
 * GAMEPAD 2 - ΧΕΙΡΙΣΤΗΣ ΜΗΧΑΝΙΣΜΩΝ
 *   DPAD ↓ / → / ↑  box θέση 0 (κάτω) / 1 / 2 (BOX_POS_CM στο RobotConfig)
 *   LB (κράτα)      box χειροκίνητα πάνω
 *   RB (κράτα)      box χειροκίνητα κάτω
 *   B  (κράτα)      servo shooter NECTAR (σπρώχνει)
 *   A  (κράτα)      servo shooter POLLEN (σπρώχνει)
 *   LT (κράτα)      flower NECTAR
 *   RT (κράτα)      flower POLLEN
 *   Y               flywheel NECTAR ON/OFF
 *   X               flywheel POLLEN ON/OFF
 */
@TeleOp(name = "GRoboFTC - TeleOp", group = "GRoboFTC")
public class GRoboTeleOp extends LinearOpMode {

    // Τρέχουσες εντολές servo intake (μοίρες) - εμφανίζονται ΣΥΝΕΧΩΣ στην οθόνη.
    // Ενημερώνονται κάθε φορά που αλλάζει θέση (X/Y), όχι από το servo.getPosition().
    private double intakeServoDeg = INTAKE_SERVO_START_DEG;

    @Override
    public void runOpMode() throws InterruptedException {
        GRobot robot = new GRobot(this);
        robot.vision.setManualExposure();

        // ----- INIT: επιλογή συμμαχίας + έλεγχος hardware -----
        while (opModeInInit()) {
            if (gamepad1.dpad_left)  robot.vision.setAlliance(false);
            if (gamepad1.dpad_right) robot.vision.setAlliance(true);

            telemetry.addData("RPM NECTAR", "%.0f", robot.nectar.currentRpm());
            telemetry.addData("RPM POLLEN", "%.0f", robot.pollen.currentRpm());
            telemetry.addData("Intake servo", "%.0f° (ενεργό %.0f° / ηρεμία %.0f°)",
                    intakeServoDeg, INTAKE_SERVO_ACTIVE_DEG, INTAKE_SERVO_REST_DEG);
            telemetry.addLine("");

            telemetry.addData("Συμμαχία", robot.vision.isRed() ? "ΚΟΚΚΙΝΗ" : "ΜΠΛΕ");
            telemetry.addLine("DPAD ← ΜΠΛΕ, DPAD → ΚΟΚΚΙΝΗ");
            telemetry.addData("Χειριστήρια", SINGLE_GAMEPAD ? "ΕΝΑ (gamepad 1)" : "ΔΥΟ");
            telemetry.addLine("");
            telemetry.addData("Κάμερα", robot.vision.isAvailable() ? "OK" : "--");
            telemetry.addData("Intake", robot.intake.isAvailable() ? "OK" : "--");
            telemetry.addData("Intake servo", robot.intake.hasServo() ? "OK" : "--");
            telemetry.addData("Box", robot.box.isAvailable() ? "OK" : "--");
            telemetry.addData("Nectar", robot.nectar.status());
            telemetry.addData("Pollen", robot.pollen.status());
            telemetry.addLine("");
            telemetry.addLine("Μετά το START: START = HOME ON/OFF, BACK = νέο HOME, DPAD ←/→ = POV/FOV");
            telemetry.update();
            sleep(20);
        }

        // ----- RUN: αρχικές καταστάσεις -----
        boolean wasAimed = false;
        boolean lastNectar = false, lastPollen = false;
        boolean lastIntakeB = false, lastIntakeA = false;   // για εναλλαγή ON/OFF του intake
        int intakeState = 0;                                // 0 = OFF, 1 = ΜΕΣΑ, -1 = ΕΞΩ
        boolean lastServoX = false, lastServoY = false;     // για ON/OFF του servo intake
        boolean intakeServoOn = false;                      // ξεκινά σε θέση ηρεμίας (INTAKE_SERVO_START_DEG)
        robot.intake.setServoDeg(INTAKE_SERVO_START_DEG);
        intakeServoDeg = INTAKE_SERVO_START_DEG;

        boolean targetSpoken = false, aimSpoken = false;
        ElapsedTime sinceTarget = new ElapsedTime();
        int lastBoxPreset = -1;          // για να αλλάζει θέση μόνο στο πάτημα
        boolean boxManual = false;       // κρατάει χειροκίνητα το box

        boolean homeLock = false;        // START = ON/OFF, BACK = νέο HOME + ON
        // Ξεκινάμε από την πραγματική κατάσταση των κουμπιών (όχι false), ώστε ένα κουμπί
        // που κρατιέται πατημένο στο START να μη μετράει ως νέο πάτημα.
        boolean lastHomeBtn = gamepad1.start, lastSetHomeBtn = gamepad1.back;
        boolean lastDpadLeft = gamepad1.dpad_left, lastDpadRight = gamepad1.dpad_right;   	// FOV/POV (DPAD ← POV, → FOV)
        boolean wasAiming = false;       // για να ξαναπάρει κατεύθυνση αναφοράς η οδήγηση μετά το σημάδεμα

        // Η θέση του START είναι το αρχικό HOME (μηδενίζει θέση, γωνία, encoders).
        robot.drive.resetPose();
        robot.drive.setHomeToCurrent();

        try {
            while (opModeIsActive()) {
                robot.vision.update();
                robot.drive.updatePose();   // οδομετρία: μετράει ΚΑΙ όταν σπρώχνουμε το ρομπότ

                // ----- RPM: πάντα στην κορυφή της οθόνης -----
                telemetry.addData("RPM NECTAR", "%.0f / %.0f", robot.nectar.currentRpm(), robot.nectar.targetRpm());
                telemetry.addData("RPM POLLEN", "%.0f / %.0f", robot.pollen.currentRpm(), robot.pollen.targetRpm());
                telemetry.addData("Intake servo", "%.0f° (ενεργό %.0f° / ηρεμία %.0f°)",
                        intakeServoDeg, INTAKE_SERVO_ACTIVE_DEG, INTAKE_SERVO_REST_DEG);
                telemetry.addLine("");

                // ----- Φωνή: «target found» μία φορά όταν βλέπει CELL ΚΑΙ είναι αναμμένο flywheel -----
                boolean readyToShoot = robot.nectar.isRunning() || robot.pollen.isRunning();
                if (readyToShoot && robot.vision.seesTarget()) {
                    sinceTarget.reset();
                    if (!targetSpoken) { telemetry.speak("target found"); targetSpoken = true; }
                } else if (sinceTarget.seconds() > 1.0) {
                    targetSpoken = false;   // το ξαναλέι μόνο αν χαθεί (ή σβήσει το flywheel) για >1 δευτ.
                }

                // ===================== HOME: START ON/OFF, BACK νέο HOME =====================
                boolean homeBtn = gamepad1.start;
                if (homeBtn && !lastHomeBtn) {
                    homeLock = !homeLock;
                    robot.drive.setHomeOverlay(homeLock);   // overlay: διόρθωση ΠΑΝΩ στην οδήγηση
                    if (homeLock) robot.aim.reset();
                    robot.drive.resetSmoothing();
                    gamepad1.rumble(150);
                    telemetry.speak(homeLock ? "home on" : "home off");
                }
                lastHomeBtn = homeBtn;

                boolean setHomeBtn = gamepad1.back;
                if (setHomeBtn && !lastSetHomeBtn) {
                    robot.drive.setHomeToCurrent();   // τωρινή θέση + γωνία = νέο HOME
                    homeLock = true;                  // και αμέσως κράτημα εδώ
                    robot.drive.setHomeOverlay(true);
                    robot.aim.reset();
                    robot.drive.resetSmoothing();
                    gamepad1.rumble(200);
                    telemetry.speak("home set");
                }
                lastSetHomeBtn = setHomeBtn;

                // ===================== ΤΡΟΠΟΣ ΟΔΗΓΗΣΗΣ: DPAD ← POV (robot), DPAD → FOV (field) =====================
                // FOV: «μπροστά» στο stick = η κατεύθυνση που είχε το ρομπότ στο START (άξονας γηπέδου),
                //      ό,τι στροφή κι αν έχει πάρει μετά.
                // POV: «μπροστά» στο stick = όπως κοιτάει τώρα το ρομπότ (όπως πριν).
                boolean dLeft = gamepad1.dpad_left;
                boolean dRight = gamepad1.dpad_right;
                if (dLeft && !lastDpadLeft) {
                    robot.drive.setFieldCentric(false);   // POV
                    robot.drive.resetSmoothing();
                    gamepad1.rumble(120);
                    telemetry.speak("pov");
                }
                if (dRight && !lastDpadRight) {
                    robot.drive.setFieldCentric(true);    // FOV
                    robot.drive.resetSmoothing();
                    gamepad1.rumble(120);
                    telemetry.speak("field of view");
                }
                lastDpadLeft = dLeft;
                lastDpadRight = dRight;

                // ===================== GAMEPAD 1: οδήγηση / σημάδεμα / HOME =====================
                boolean homeArrived = false;
                if (homeLock) {
                    robot.aim.reset();
                    // ΟΔΗΓΗΣΗ ΚΑΝΟΝΙΚΑ + παράλληλη διόρθωση HOME μέσα στο drive() (overlay).
                    // Αν σε στουκάρουν, το ρομπότ επιστρέφει μόνο του στη θέση του.
                    robot.drive.driveManual(gamepad1, gamepad1.left_bumper);
                    homeArrived = robot.drive.isAtTarget();
                    wasAimed = false;
                    aimSpoken = false;
                } else if (gamepad1.right_bumper) {
                    wasAiming = true;
                    boolean aimed = robot.aim.step(Drive.deadzone(gamepad1.left_stick_x));
                    if (aimed && !wasAimed) gamepad1.rumble(300);
                    if (aimed && !aimSpoken) { telemetry.speak("shoot"); aimSpoken = true; }
                    wasAimed = aimed;
                    telemetry.addLine(aimed ? ">>> ΣΗΜΑΔΕΜΕΝΟ <<<" : "ΣΗΜΑΔΕΜΑ...");
                } else {
                    robot.aim.reset();
                    if (wasAiming) {
                        robot.drive.resetSmoothing();   // νέα κατεύθυνση αναφοράς: αλλιώς το heading hold γυρίζει πίσω στην παλιά
                        wasAiming = false;
                    }
                    robot.drive.driveManual(gamepad1, gamepad1.left_bumper);
                    wasAimed = false;
                    aimSpoken = false;
                }
                if (homeLock) telemetry.addLine(homeArrived ? ">>> HOME <<<" : "ΕΠΙΣΤΡΟΦΗ ΣΤΟ HOME...");
                telemetry.addData("HOME", "%s  απόσταση %.1f cm, γωνία %.1f°  [%s]",
                        homeLock ? "ON" : "OFF", robot.drive.homeDistCm(), robot.drive.homeHeadingErrDeg(),
                        robot.drive.poseDebug());
                telemetry.addData("Θέση x/y", "%.1f / %.1f cm", robot.drive.xCm(), robot.drive.yCm());
                telemetry.addData("Ακρίβεια (LB)", gamepad1.left_bumper ? "ON - αργά" : "OFF");
                telemetry.addData("Οδήγηση", "%s  (DPAD ← POV · → FOV)",
                        robot.drive.isFieldCentric() ? "FOV - γήπεδο" : "POV - ρομπότ");

                // ===================== ΜΗΧΑΝΙΣΜΟΙ =====================
                // Intake: ΠΑΝΤΑ από το gamepad 1 - εναλλαγή ON/OFF (B = μέσα, A = έξω)
                boolean btnB = gamepad1.b;
                boolean btnA = gamepad1.a;
                if (btnB && !lastIntakeB) intakeState = (intakeState == 1)  ? 0 : 1;
                if (btnA && !lastIntakeA) intakeState = (intakeState == -1) ? 0 : -1;
                lastIntakeB = btnB;
                lastIntakeA = btnA;

                boolean intakeIn  = (intakeState == 1);
                boolean intakeOut = (intakeState == -1);

                // Servo intake: gamepad 1, X = ON (ενεργό/κατεβασμένο), Y = OFF (ηρεμία)
                // Μόνο με δύο χειριστήρια, γιατί στο single mode τα X/Y είναι τα flywheels
                if (!SINGLE_GAMEPAD) {
                    boolean btnX = gamepad1.x;
                    boolean btnY = gamepad1.y;
                    if (btnX && !lastServoX) {
                        intakeServoOn = true;
                        robot.intake.servoActive();
                        intakeServoDeg = INTAKE_SERVO_ACTIVE_DEG;
                    }
                    if (btnY && !lastServoY) {
                        intakeServoOn = false;
                        robot.intake.servoRest();
                        intakeServoDeg = INTAKE_SERVO_REST_DEG;
                    }
                    lastServoX = btnX;
                    lastServoY = btnY;
                }

                // Οι υπόλοιπες εντολές από το σωστό χειριστήριο
                boolean toggleNectar, togglePollen, fireNectar, firePollen;
                int boxPreset = -1;                  // 0/1/2 = θέση box, -1 = καμία
                if (SINGLE_GAMEPAD) {
                    if (gamepad1.dpad_down)  boxPreset = 0;   // κάτω
                    if (gamepad1.dpad_up)    boxPreset = gamepad1.left_bumper ? 1 : 2;   // ↑ πάνω, LB+↑ μέση
                    // (το DPAD → στο single mode είναι πλέον FOV — δες πιο πάνω)
                    toggleNectar = gamepad1.y;
                    togglePollen = gamepad1.x;
                    boolean rt   = gamepad1.right_trigger > 0.5;
                    fireNectar   = rt && robot.nectar.isRunning();
                    firePollen   = rt && robot.pollen.isRunning();
                } else {
                    if (gamepad2.dpad_down)  boxPreset = 0;   // κάτω
                    if (gamepad2.dpad_right) boxPreset = 1;   // μέση
                    if (gamepad2.dpad_up)    boxPreset = 2;   // πάνω
                    toggleNectar = gamepad2.y;
                    togglePollen = gamepad2.x;
                    fireNectar   = false;   // η βολή στο gamepad 2 γίνεται χειροκίνητα (B/A servo, LT/RT flower)
                    firePollen   = false;
                }

                // Intake (μόνο το μοτέρ, το servo ελέγχεται ξεχωριστά)
                if      (intakeIn)  robot.intake.in();
                else if (intakeOut) robot.intake.out();
                else                robot.intake.stop();

                // Box: θέσεις με πάτημα (0 = κάτω, 1 = μέση, 2 = πάνω) - ύψη στο BOX_POS_CM
                if (boxPreset >= 0 && boxPreset != lastBoxPreset) {
                    robot.box.goToPreset(boxPreset);
                    boxManual = false;
                }
                lastBoxPreset = boxPreset;

                // Box: χειροκίνητα με κράτημα (μόνο στο gamepad 2)
                if (!SINGLE_GAMEPAD) {
                    if (gamepad2.left_bumper) {
                        robot.box.raise();
                        boxManual = true;
                    } else if (gamepad2.right_bumper) {
                        robot.box.lower();
                        boxManual = true;
                    } else if (boxManual) {
                        robot.box.stop();
                        boxManual = false;
                    }
                }

                // Flywheels: εναλλαγή ON/OFF μόνο τη στιγμή του πατήματος
                if (toggleNectar && !lastNectar) robot.nectar.toggle();
                if (togglePollen && !lastPollen) robot.pollen.toggle();
                lastNectar = toggleNectar;
                lastPollen = togglePollen;

                // Βολή: όσο κρατάς RT (single) / μηδενίζεις τα αυτόματα και μετά υπερισχύουν τα χειροκίνητα (two)
                boolean firingNectar = robot.nectar.fire(fireNectar);
                boolean firingPollen = robot.pollen.fire(firePollen);

                // ===================== ΧΕΙΡΟΚΙΝΗΤΑ SERVO (gamepad 2, μόνο two-gamepad) =====================
                boolean manualPushNectar = false, manualPushPollen = false;
                boolean manualFlowerNectar = false, manualFlowerPollen = false;
                if (!SINGLE_GAMEPAD) {
                    manualPushNectar   = gamepad2.b;                    // servo shooter NECTAR
                    manualPushPollen   = gamepad2.a;                    // servo shooter POLLEN
                    manualFlowerNectar = gamepad2.left_trigger  > 0.5;  // flower NECTAR
                    manualFlowerPollen = gamepad2.right_trigger > 0.5;  // flower POLLEN

                    if (manualPushNectar)   robot.nectar.pushServo(true);
                    if (manualPushPollen)   robot.pollen.pushServo(true);
                    if (manualFlowerNectar) robot.nectar.runFlower();
                    if (manualFlowerPollen) robot.pollen.runFlower();
                }

                // ===================== ΧΡΩΜΑΤΟΦΟΡΟ =====================
                telemetry.addData("Intake", intakeIn ? "ΜΕΣΑ" : intakeOut ? "ΕΞΩ" : "OFF");
                telemetry.addData("Servo intake", intakeServoOn ? "ON" : "OFF");
                telemetry.addData("Box", robot.box.status());
                telemetry.addData("Χειροκίνητα (gp2)", "servoN:%s servoP:%s flowerN:%s flowerP:%s",
                        manualPushNectar ? "ON" : "-", manualPushPollen ? "ON" : "-",
                        manualFlowerNectar ? "ON" : "-", manualFlowerPollen ? "ON" : "-");
                telemetry.addData("Στόχος", robot.vision.targetName() + " (" + robot.vision.tagsSeen() + ")");
                if (robot.vision.hasTarget()) {
                    telemetry.addData("Bearing / yaw / απόσταση", "%.1f° / %.1f° / %.0f cm",
                            robot.vision.bearing(), robot.vision.yaw(), robot.vision.rangeCm());
                }
                telemetry.addData("NECTAR", "%s %s%s",
                        robot.nectar.isRunning() ? "ON " : "OFF",
                        robot.nectar.isReady() ? "ΕΤΟΙΜΟΣ" : "",
                        firingNectar ? " ΒΟΛΗ" : "");
                telemetry.addData("Nectar ticks/s",
                        robot.nectar.getRawVelocity());
                telemetry.addData("POLLEN", "%s %s%s",
                        robot.pollen.isRunning() ? "ON " : "OFF",
                        robot.pollen.isReady() ? "ΕΤΟΙΜΟΣ" : "",
                        firingPollen ? " ΒΟΛΗ" : "");
                telemetry.addData("Γωνία", "%.1f°", robot.drive.heading());
                telemetry.addData("Συμμαχία", robot.vision.isRed() ? "ΚΟΚΚΙΝΗ" : "ΜΠΛΕ");
                telemetry.addData("Κάμερα", robot.vision.isAvailable() ? "OK" : "--");
                telemetry.update();
            }
        } finally {
            robot.stopAll();
            robot.vision.close();
        }
    }
}
