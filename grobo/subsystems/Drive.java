package org.firstinspires.ftc.teamcode.grobo.subsystems;

import static org.firstinspires.ftc.teamcode.grobo.RobotConfig.*;

import com.arcrobotics.ftclib.drivebase.MecanumDrive;
import com.arcrobotics.ftclib.hardware.motors.Motor;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/*
 * ΟΔΗΓΗΣΗ (mecanum + encoders + γυροσκόπιο)
 *
 *   drive(strafe, forward, turn)  άμεση εντολή (strafe + = δεξιά, turn + = δεξιόστροφα)
 *   driveManual(gamepad1)         οδήγηση με sticks
 *   driveCm(cm)                   ευθεία μπροστά (+) / πίσω (−), κρατώντας κατεύθυνση
 *   strafeCm(cm)                  ΠΛΑΓΙΑ δεξιά (+) / αριστερά (−), κρατώντας κατεύθυνση
 *   turnToHeading(deg)            στροφή σε απόλυτη γωνία (αριστερά = +)
 *   turnDeg(deg)                  στροφή κατά τόσες μοίρες (αριστερά = +)
 *
 * ΟΔΟΜΕΤΡΙΑ + ΘΕΣΗ HOME:
 *   updatePose()                  ενημερώνει x/y από encoders (ΚΑΛΕΣΤΕ ΤΟ ΣΕ ΚΑΘΕ LOOP!)
 *   xCm() / yCm()                 θέση: x = μπροστά, y = αριστερά (cm, από την τελευταία resetPose)
 *   setHomeToCurrent()            αποθηκεύει την τωρινή θέση+γωνία ως HOME
 *   stepHome()                    ΜΗ blocking: ένα βήμα προς το HOME, επιστρέφει true αν έφτασε
 *   goHome()                      blocking: επιστροφή στο HOME (και σπρώχνοντας με το χέρι!)
 *
 * ΓΙΑΤΙ ΤΟ STRAFE ΗΤΑΝ ΠΡΟΒΛΗΜΑΤΙΚΟ (και τι διορθώθηκε εδώ):
 *   1) Δεν υπήρχε ΚΑΜΙΑ μέτρηση πλάγιας κίνησης. Το positionCm() είναι ΜΕΣΟΣ ΟΡΟΣ
 *      των 4 encoders: στο strafe οι τροχοί γυρνάνε αντίθετα ζευγάρια και ο μέσος
 *      όρος ΜΗΔΕΝΙΖΕΤΑΙ. Άρα ούτε έλεγχος απόστασης γινόταν, ούτε διόρθωση πορείας.
 *   2) Δεν υπήρχε strafeCm() με διόρθωση κατεύθυνσης (όπως έχει το driveCm με το gyro).
 *      Το πλάγιο πήγαινε "ανοιχτό" (open-loop): κάθε διαφορά ισχύος/τριβής μεταξύ
 *      μοτέρ έδινε και λίγη στροφή, που ποτέ δεν διορθωνόταν.
 *   3) Στο χειροκίνητο strafe ο οδηγός δίνει ταυτόχρονα και turn από το δεξί stick
 *      με χώσιμο λάθος, χωρίς καμία κράτηση της κατεύθυνσης από το πρόγραμμα.
 *   Τώρα: η θέση υπολογίζεται από encoders+IMU (x/y/γωνία) και ΟΛΕΣ οι αυτόματες
 *   κινήσεις (driveCm/strafeCm/goHome) διορθώνουν και απόσταση ΚΑΙ κατεύθυνση.
 */
public class Drive {

    private final LinearOpMode opMode;
    private final Motor[] motors;
    private final MecanumDrive mecanum;
    private final IMU imu;

    // ----- οδομετρία / home -----
    private double poseX = 0, poseY = 0;          // cm: x μπροστά, y αριστερά
    private final double[] lastEnc = new double[4]; // τελευταία κανονικοποιημένη ένδειξη (ticks)
    private double lastHeading = 0;               // τελευταία γωνία για τον υπολογισμό της περιστροφής
    private boolean poseInit = false;
    private boolean hasHome = false;
    private double homeX = 0, homeY = 0, homeDeg = 0;

    // ----- κράτηση κατεύθυνσης στην χειροκίνητη οδήγηση (για strafe χωρίς να στρίβει) -----
    private boolean manualHold = false;
    private double manualHoldDeg = 0;

    public Drive(LinearOpMode opMode) {
        this.opMode = opMode;

        Motor fl = new Motor(opMode.hardwareMap, M_FRONT_LEFT);
        Motor fr = new Motor(opMode.hardwareMap, M_FRONT_RIGHT);
        Motor bl = new Motor(opMode.hardwareMap, M_BACK_LEFT);
        Motor br = new Motor(opMode.hardwareMap, M_BACK_RIGHT);
        motors = new Motor[]{fl, fr, bl, br};
        for (Motor m : motors) {
            m.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
            m.resetEncoder();
        }
        mecanum = new MecanumDrive(fl, fr, bl, br);

        imu = opMode.hardwareMap.get(IMU.class, IMU_NAME);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
        imu.resetYaw();
        resetPose();
    }

    // ---------------------------------------------------------------- βασικά

    /** strafe + = δεξιά, forward + = μπροστά, turn + = δεξιόστροφα. */
    public void drive(double strafe, double forward, double turn) {
        mecanum.driveRobotCentric(strafe, forward, turn);
    }

    public void stop() {
        mecanum.stop();
    }

    /** Αριστερό stick = κίνηση, δεξί stick = στροφή. */
    public void driveManual(Gamepad g) {
        driveManual(g, false);
    }

    /**
     * Όπως driveManual, αλλά με slow = true κινείται αργά για ακρίβεια.
     * Με MANUAL_HEADING_HOLD = true: όταν ο οδηγός κινείται (π.χ. ΠΛΑΓΙΑ) χωρίς να αγγίζει
     * το δεξί stick, το γυροσκόπιο κρατάει την κατεύθυνση σταθερή — το strafe δεν «στρίβει»
     * από μόνο του λόγω τριβής/ρολερών. Μόλις δώσει στροφή, το turn περνάει κανονικά.
     * (Η θέση x/y συνεχίζει να μετριέται από τους encoders με updatePose() σε κάθε κύκλο.)
     */
    public void driveManual(Gamepad g, boolean slow) {
        double move = slow ? SLOW_DRIVE : 1.0;
        double turn = slow ? SLOW_TURN  : 1.0;
        double strafe  = deadzone(g.left_stick_x) * move;
        double forward = deadzone(-g.left_stick_y) * move;
        double turnStick = deadzone(g.right_stick_x) * turn;

        if (!MANUAL_HEADING_HOLD || turnStick != 0 || (strafe == 0 && forward == 0)) {
            manualHold = false;
            drive(strafe, forward, turnStick);
            return;
        }
        double h = heading();
        if (!manualHold) { manualHold = true; manualHoldDeg = h; }
        double err = angleDiff(manualHoldDeg, h);   // + = πρέπει να στρίψει αριστερά
        double corr = clip(-HEADING_SIGN * MANUAL_HEADING_KP * err, MANUAL_HEADING_MAX);
        drive(strafe, forward, corr);
    }

    // ---------------------------------------------------------------- αισθητήρες

    /** Γωνία σε μοίρες (αριστερά = θετικό). */
    public double heading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    public void resetHeading() {
        imu.resetYaw();
        lastHeading = heading();
    }

    /** Μέση θέση των 4 τροχών σε εκατοστά (μόνο μπρος-πίσω! Στο strafe μηδενίζεται). */
    public double positionCm() {
        double sum = 0;
        for (int i = 0; i < 4; i++) sum += ENC_SIGN[i] * motors[i].getCurrentPosition();
        return sum / 4.0 / TICKS_PER_CM;
    }

    /** Μηδενίζει τους 4 encoders. */
    public void resetEncoders() {
        for (Motor m : motors) m.resetEncoder();
        resetPose();
    }

    public int encoder(int index) {
        return ENC_SIGN[index] * motors[index].getCurrentPosition();
    }

    // ---------------------------------------------------------------- οδομετρία

    /** Κανονικοποιημένοι encoders (ticks που ΑΥΞΑΝΟΝΤΑΙ όταν ο τροχός γυρνάει μπροστά). */
    private double[] normEnc() {
        double[] e = new double[4];
        for (int i = 0; i < 4; i++) e[i] = ENC_SIGN[i] * motors[i].getCurrentPosition();
        return e;
    }

    /** Μηδενίζει τη θέση οδομετρίας (0,0) στην τωρινή φυσική θέση. ΔΕΝ κουνάει το ρομπότ. */
    public void resetPose() {
        poseX = 0;
        poseY = 0;
        double[] e = normEnc();
        System.arraycopy(e, 0, lastEnc, 0, 4);
        lastHeading = heading();
        poseInit = true;
    }

    /**
     * Ενημερώνει τη θέση (x,y) από τις μεταβολές των encoders από την προηγούμενη κλήση.
     * ΚΑΛΕΣΤΕ ΤΟ ΣΕ ΚΑΘΕ LOOP, ακόμα κι όταν οδηγείτε χειροκίνητα ή σπρώχνετε το ρομπότ:
     * αν μεσολαβήσει κίνηση χωρίς κλήση, χαθεί η αντίστοιχη μετατόπιση.
     *   dFwd   (ticks) = μέσος όρος των 4       -> κίνηση μπροστά−πίσω
     *   dLeft  (ticks) = (−FL +FR +BL −BR)/4  -> κίνηση αριστερά−δεξιά (ΣΤΟ STRAFE ΔΕΝ ΜΗΔΕΝΙΖΕΤΑΙ)
     * και η περιστροφή της κίνησης γίνεται με τη γωνία του IMU.
     */
    public void updatePose() {
        if (!poseInit) resetPose();
        double[] e = normEnc();
        double dFL = e[0] - lastEnc[0], dFR = e[1] - lastEnc[1];
        double dBL = e[2] - lastEnc[2], dBR = e[3] - lastEnc[3];
        System.arraycopy(e, 0, lastEnc, 0, 4);

        double dFwdTicks  = (dFL + dFR + dBL + dBR) / 4.0;
        double dLeftTicks = (-dFL + dFR + dBL - dBR) / 4.0;

        double dF = dFwdTicks / TICKS_PER_CM;
        double dL = STRAFE_ENC_SIGN * STRAFE_CM_SCALE * dLeftTicks / TICKS_PER_CM;

        double h = heading();
        double th = Math.toRadians(h);
        poseX += dF * Math.cos(th) - dL * Math.sin(th);
        poseY += dF * Math.sin(th) + dL * Math.cos(th);
        lastHeading = h;
    }

    /** Θέση x (cm μπροστά από την τελευταία resetPose). Καλεί updatePose() μόνο του. */
    public double xCm() { updatePose(); return poseX; }

    /** Θέση y (cm ΑΡΙΣΤΕΡΑ από την τελευταία resetPose). Καλεί updatePose() μόνο του. */
    public double yCm() { updatePose(); return poseY; }

    /** Απόσταση (cm) από ένα σημείο της οδομετρίας. */
    public double distToCm(double tx, double ty) {
        updatePose();
        return Math.hypot(tx - poseX, ty - poseY);
    }

    // ---------------------------------------------------------------- HOME

    /** Αποθηκεύει την ΤΩΡΙΝΗ θέση και γωνία ως HOME (το σημείο επιστροφής). */
    public void setHomeToCurrent() {
        updatePose();
        homeX = poseX;
        homeY = poseY;
        homeDeg = heading();
        hasHome = true;
    }

    public boolean hasHome() { return hasHome; }
    public double homeX()    { return homeX; }
    public double homeY()    { return homeY; }
    public double homeDeg()  { return homeDeg; }

    /** Απόσταση (cm) από το HOME. */
    public double homeDistCm() {
        return hasHome ? distToCm(homeX, homeY) : Double.NaN;
    }

    /**
     * ΕΝΑ βήμα (μη blocking) προς ένα σημείο: διορθώνει ταυτόχρονα
     * απόσταση (μπρος/πίσω + πλάγια) ΚΑΙ γωνία. Επιστρέφει true όταν έφτασε
     * (θέση εντός HOME_TOL_CM και γωνία εντός HOME_TOL_DEG) — τότε σταματάει.
     * Ιδανικό για TeleOp loop: καλέστε το κάθε κύκλο όσο κρατάτε το κουμπί.
     */
    public boolean stepTowards(double tx, double ty, double targetDeg) {
        updatePose();
        double ex = tx - poseX;                 // σφάλμα στον κόσμο (cm)
        double ey = ty - poseY;
        double dist = Math.hypot(ex, ey);

        double hRad = Math.toRadians(heading());
        double sin = Math.sin(hRad), cos = Math.cos(hRad);
        double errFwd  =  ex * cos + ey * sin;  // σφάλμα στον άξονα του ρομπότ: μπροστά
        double errLeft = -ex * sin + ey * cos;  // σφάλμα στον άξονα του ρομπότ: αριστερά

        double headingErr = angleDiff(targetDeg, heading());
        boolean posOk  = dist < HOME_TOL_CM;
        boolean angOk  = Math.abs(headingErr) < HOME_TOL_DEG;
        if (posOk && angOk) { stop(); return true; }

        double fwdCmd = 0, strafeCmd = 0;
        if (!posOk) {
            double mag = Math.min(HOME_MAX_POWER, HOME_MIN_POWER + HOME_KP_PER_CM * dist);
            fwdCmd    = errFwd  / dist * mag;
            // drive() θέλει strafe + = δεξιά, άρα το "αριστερά" μπαίνει αρνητικό
            strafeCmd = HOME_STRAFE_SIGN * (-errLeft / dist * mag);
        }
        double turnCmd = angOk ? 0
                : clip(-HEADING_SIGN * HOME_HEADING_KP * headingErr, MAX_HEADING_TURN);
        if (!angOk && Math.abs(turnCmd) < TURN_MIN_POWER && posOk)
            turnCmd = -HEADING_SIGN * Math.signum(headingErr) * TURN_MIN_POWER;

        drive(strafeCmd, fwdCmd, turnCmd);
        return false;
    }

    /** ΜΗ blocking βήμα επιστροφής στο HOME. true = έφτασε (σταματημένο στην θέση). */
    public boolean stepHome() {
        if (!hasHome) { stop(); return true; }
        return stepTowards(homeX, homeY, homeDeg);
    }

    /** Blocking επιστροφή στο HOME: γυρνάει ξανά και ξανά διορθώνοντας μέχρι να φτάσει. */
    public boolean goHome() {
        if (!hasHome) return false;
        ElapsedTime t = new ElapsedTime();
        boolean arrived = false;
        while (opMode.opModeIsActive() && t.seconds() < HOME_TIMEOUT_S) {
            arrived = stepHome();
            if (arrived) break;
            opMode.telemetry.addData("goHome", "σφάλμα %.1f cm", homeDistCm());
            opMode.telemetry.update();
        }
        stop();
        opMode.sleep(100);
        return arrived;
    }

    /** Blocking κίνηση σε απόλυτη θέση οδομετρίας (x,y cm + γωνία μοίρες, αριστερά = +). */
    public boolean goToPose(double tx, double ty, double targetDeg) {
        ElapsedTime t = new ElapsedTime();
        boolean arrived = false;
        while (opMode.opModeIsActive() && t.seconds() < HOME_TIMEOUT_S) {
            arrived = stepTowards(tx, ty, targetDeg);
            if (arrived) break;
            opMode.telemetry.addData("goToPose", "x %.1f y %.1f -> %.1f / %.1f",
                    poseX, poseY, tx, ty);
            opMode.telemetry.update();
        }
        stop();
        opMode.sleep(100);
        return arrived;
    }

    // ---------------------------------------------------------------- αυτόματες κινήσεις

    /** Ευθεία μπροστά (+) ή πίσω (−) τόσα εκατοστά, κρατώντας την κατεύθυνση. */
    public void driveCm(double cm) {
        double start = positionCm();
        double target = start + cm;
        double targetHeading = heading();
        ElapsedTime t = new ElapsedTime();
        String result = "TIMEOUT: δεν έφτασε στον στόχο";

        while (opMode.opModeIsActive() && t.seconds() < DRIVE_TIMEOUT_S) {
            double pos = positionCm();
            double err = target - pos;

            // 1. Έφτασε
            if (Math.abs(err) < DRIVE_TOL_CM) { result = "ΕΦΤΑΣΕ"; break; }

            // 2. Ξεπέρασε τον στόχο (το σφάλμα άλλαξε πρόσημο) -> σταματά, δεν γυρίζει πίσω
            if (Math.signum(err) != Math.signum(cm)) { result = "ΞΕΠΕΡΑΣΕ τον στόχο"; break; }

            // 3. Ασφάλεια: μετά από 0,7 δευτ. οι encoders δεν έχουν μετρήσει σχεδόν τίποτα
            //    ή μετράνε προς τα ΠΙΣΩ -> λάθος ENC_SIGN ή αποσυνδεδεμένο καλώδιο encoder
            double moved = (pos - start) * Math.signum(cm);
            if (t.seconds() > 0.7 && moved < 1.0) {
                result = "ΣΤΟΠ: οι encoders δεν μετράνε σωστά (δες ENC_SIGN)";
                break;
            }

            double power = DRIVE_MAX_POWER * Math.min(1.0, Math.abs(err) / SLOW_DOWN_CM);
            power = Math.max(power, DRIVE_MIN_POWER);
            power = Math.min(power, DRIVE_MIN_POWER + ACCEL_PER_S * t.seconds());

            double headingErr = angleDiff(targetHeading, heading());
            double turn = clip(-HEADING_SIGN * HEADING_KP * headingErr, MAX_HEADING_TURN);

            drive(0, Math.signum(err) * power, turn);

            opMode.telemetry.addData("driveCm", "στόχος %.1f cm, διένυσε %.1f cm", cm, pos - start);
            opMode.telemetry.addData("Encoders FL/FR/BL/BR", "%d / %d / %d / %d",
                    encoder(0), encoder(1), encoder(2), encoder(3));
            opMode.telemetry.update();
        }
        stop();

        opMode.telemetry.addData("driveCm", result);
        opMode.telemetry.addData("Διένυσε", "%.1f cm από %.1f", positionCm() - start, cm);
        opMode.telemetry.addData("Encoders FL/FR/BL/BR", "%d / %d / %d / %d",
                encoder(0), encoder(1), encoder(2), encoder(3));
        opMode.telemetry.update();
        opMode.sleep(150);
    }

    /**
     * ΠΛΑΓΙΑ κίνηση: δεξιά (+) ή αριστερά (−) τόσα εκατοστά, κρατώντας την κατεύθυνση.
     * Χρησιμοποιεί την οδομετρία (x/y) — το positionCm() ΔΕΝ δουλεύει στο strafe.
     * Αριστερά/δεξιά εδώ είναι σε σχέση με το ΠΟΥ ΚΟΙΤΑΕΙ το ρομπότ τώρα.
     */
    public void strafeCm(double cm) {
        updatePose();
        double hRad = Math.toRadians(heading());
        double sin = Math.sin(hRad), cos = Math.cos(hRad);
        // δεξί διάνυσμα του ρομπότ στον κόσμο: (sin, −cos)
        double tx = poseX + sin * cm;
        double ty = poseY - cos * cm;
        double keepHeading = heading();   // κρατάμε την κατεύθυνση έναρξης σε όλη τη διαδρομή
        double startDist = Math.abs(cm);
        ElapsedTime t = new ElapsedTime();
        boolean arrived = false;
        String result = "TIMEOUT: δεν έφτασε στον στόχο";

        while (opMode.opModeIsActive() && t.seconds() < DRIVE_TIMEOUT_S) {
            arrived = stepTowards(tx, ty, keepHeading);
            if (arrived) { result = "ΕΦΤΑΣΕ"; break; }

            // Ασφάλεια: μετά από 0,7 δευτ. η πλάγια θέση δεν άλλαξε σχεδόν καθόλου
            // -> λάθος STRAFE_ENC_SIGN/HOME_STRAFE_SIGN ή encoders
            if (t.seconds() > 0.7 && startDist - distToCm(tx, ty) < 1.0 && t.seconds() < 1.5) {
                result = "ΣΤΟΠ: η πλάγια οδομετρία δεν μετράει σωστά (δες STRAFE_ENC_SIGN)";
                break;
            }
            opMode.telemetry.addData("strafeCm", "στόχος %.1f cm, έφτασε %.1f cm",
                    cm, startDist - distToCm(tx, ty));
            opMode.telemetry.update();
        }
        stop();
        opMode.telemetry.addData("strafeCm", result);
        opMode.telemetry.update();
        opMode.sleep(150);
    }

    /** Στροφή σε απόλυτη γωνία (μοίρες, αριστερά = +). */
    public void turnToHeading(double targetDeg) {
        ElapsedTime t = new ElapsedTime();
        while (opMode.opModeIsActive() && t.seconds() < TURN_TIMEOUT_S) {
            double err = angleDiff(targetDeg, heading());   // + = πρέπει να στρίψει αριστερά
            if (Math.abs(err) < TURN_TOL_DEG) break;

            double power = Math.min(TURN_MAX_POWER, TURN_MIN_POWER + TURN_KP * Math.abs(err));
            drive(0, 0, -HEADING_SIGN * Math.signum(err) * power);   // FTCLib: + = δεξιά
        }
        stop();
        opMode.sleep(150);
    }

    /** Στροφή κατά τόσες μοίρες από την τωρινή γωνία (αριστερά = +). */
    public void turnDeg(double deg) {
        turnToHeading(heading() + deg);
    }

    // ---------------------------------------------------------------- βοηθητικά

    public static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0 : value;
    }

    /** Διαφορά γωνιών, πάντα από −180 έως +180. */
    public static double angleDiff(double target, double current) {
        double d = target - current;
        while (d > 180)  d -= 360;
        while (d < -180) d += 360;
        return d;
    }

    private static double clip(double v, double max) {
        return Math.max(-max, Math.min(max, v));
    }
}
