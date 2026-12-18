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
 * ΟΔΗΓΗΣΗ (mecanum + encoders + γυροσκόπιο + οδομετρία + κράτημα θέσης / HOME)
 *
 *   drive(strafe, forward, turn)  άμεση εντολή (strafe + = δεξιά, forward + = μπροστά, turn + = δεξιά)
 *   driveManual(gamepad1)         οδήγηση με sticks
 *   driveCm(cm)                   ευθεία μπροστά (+) / πίσω (−)
 *   strafeCm(cm)                  πλάγια δεξιά (+) / αριστερά (−)
 *   turnToHeading(deg)            στροφή σε απόλυτη γωνία (αριστερά = +)
 *   turnDeg(deg)                  στροφή κατά τόσες μοίρες (αριστερά = +)
 *
 * ΚΡΑΤΗΜΑ ΘΕΣΗΣ (αν σε στουκάρουν, ξαναβρίσκει τη θέση του):
 *   updatePose()                  ΚΑΘΕ κύκλο (και όταν το σπρώχνει κάποιος με το χέρι)
 *   setHomeToCurrent()            αποθηκεύει την τωρινή θέση + γωνία ως στόχο (HOME)
 *   setHomeOverlay(true)          ΠΑΡΑΛΛΗΛΑ με TeleOp: κάθε drive()/driveManual() προσθέτει
 *                                 και τη διόρθωση προς τον στόχο (αν σε στουκάρουν, επιστρέφει)
 *   beginPoseHold()               Auto: κρατά την ΤΩΡΙΝΗ θέση όσο δουλεύουν οι μηχανισμοί
 *   updatePoseHold()              Auto: ένα βήμα διόρθωσης (true = μέσα στα όρια)
 *   goToPose(x,y,deg)             Auto: blocking μετάβαση σε απόλυτη θέση (οδομετρία)
 *   goToHome()                    Auto: blocking επιστροφή στο HOME
 *
 * Οδομετρία: x = μπροστά (στη γωνία 0), y = αριστερά, γωνία από το IMU (αριστερά = +).
 * Ρυθμίσεις: RobotConfig -> HOME_* / STRAFE_ENC_SIGN / STRAFE_CM_SCALE.
 */
public class Drive {

    private final LinearOpMode opMode;
    private final Motor[] motors;
    private final MecanumDrive mecanum;
    private final IMU imu;

    // ----- ομαλότητα χειροκίνητης οδήγησης (smooth drive) -----
    private double smStrafe = 0, smForward = 0, smTurn = 0;
    private final ElapsedTime manualTimer = new ElapsedTime();
    private double holdHeadingDeg = 0;   // κατεύθυνση που κρατάει το γυροσκόπιο όταν δεν στρίβουμε

    // ----- οδομετρία -----
    private final int[] lastEnc = new int[4];   // προηγούμενες ενδείξεις (με ENC_SIGN)
    private double poseX = 0, poseY = 0;        // cm
    private double lastPoseHeadingDeg = 0;
    private boolean poseSeeded = false;         // έχει πάρει αρχική μέτρηση encoder;

    // ----- στόχος θέσης (HOME / pose hold) -----
    private double homeX = 0, homeY = 0, homeHeadingDeg = 0;   // τελευταίο αποθηκευμένο HOME
    private double targetX = 0, targetY = 0, targetHeadingDeg = 0; // ενεργός στόχος
    private boolean poseTargetSet = false;
    private boolean overlay = false;        // προσθέτει διόρθωση σε κάθε drive()
    private boolean fieldCentric = false;   // false = POV (robot-centric), true = FOV (field-centric)
    private boolean settled = true;         // μέσα στα όρια -> δεν διορθώνει (νεκρή ζώνη)
    private double stallBoost = 0;          // επιπλέον ισχύς αν κολλήσει
    private double stallRefDist = 0;        // απόσταση στην αρχή του παραθύρου stall
    private final ElapsedTime correctTimer = new ElapsedTime();
    private final ElapsedTime stallTimer = new ElapsedTime();
    private String debug = "-";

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
        manualTimer.reset();

        holdHeadingDeg = heading();
        homeHeadingDeg = holdHeadingDeg;
        lastPoseHeadingDeg = holdHeadingDeg;
    }

    // ---------------------------------------------------------------- βασικά

    /**
     * strafe + = δεξιά, forward + = μπροστά, turn + = δεξιόστροφα.
     * Αν το overlay/HOME είναι ON, προστίθεται αυτόματα η διόρθωση προς τον στόχο.
     */
    public void drive(double strafe, double forward, double turn) {
        if (overlay && poseTargetSet) {
            boolean idle = Math.abs(strafe) + Math.abs(forward) + Math.abs(turn) < HOME_OVERLAY_IDLE_CMD;
            double w = idle ? 1.0 : HOME_ASSIST_SCALE_DRIVING;
            double[] c = correction();
            strafe  += c[0] * w;
            forward += c[1] * w;
            turn    += c[2] * w;
        }
        driveRaw(strafe, forward, turn);
    }

    /** Καθαρή εντολή μοτέρ χωρίς overlay (για driveCm / strafeCm / turnToHeading / pose hold). */
    private void driveRaw(double strafe, double forward, double turn) {
        mecanum.driveRobotCentric(clipUnit(strafe), clipUnit(forward), clipUnit(turn));
    }

    public void stop() {
        mecanum.stop();
        resetSmoothing();
    }

    /** Μηδενίζει το φίλτρο ομαλότητας (χρησιμοποιείται όταν αναλαμβάνει αυτόματη κίνηση). */
    public void resetSmoothing() {
        smStrafe = 0;
        smForward = 0;
        smTurn = 0;
        manualTimer.reset();
        holdHeadingDeg = heading();
    }

    /** Αριστερό stick = κίνηση, δεξί stick = στροφή. */
    public void driveManual(Gamepad g) {
        driveManual(g, false);
    }

    /** Όπως driveManual, αλλά με slow = true κινείται αργά για ακρίβεια. */
    public void driveManual(Gamepad g, boolean slow) {
        double dt = Math.max(manualTimer.seconds(), 0.001);
        manualTimer.reset();

        // Αν η driveManual δεν κλήθηκε για λίγο (π.χ. σημάδεμα με RB), η παλιά κατεύθυνση
        // αναφοράς δεν ισχύει πια: πάρε την τωρινή, αλλιώς το ρομπότ γυρίζει πίσω μόνο του.

        if (dt > 0.25) {
            holdHeadingDeg = heading();
        }
        double move = slow ? SLOW_DRIVE : 1.0;
        double turn = slow ? SLOW_TURN  : 1.0;

        // 1) καμπύλη + συνεχές deadzone: ήπια εκκίνηση κοντά στο κέντρο, χωρίς απότομο άλμα
        double tStrafe  = stick(g.left_stick_x)  * move;
        double tForward = stick(-g.left_stick_y) * move;
        double tTurn    = stick(g.right_stick_x) * turn;

        // 1α) FOV (field-centric): στρέφει την εντολή των sticks με τη γωνία του ρομπότ,
        //     ώστε «μπροστά» στο stick = πάντα η ίδια κατεύθυνση γηπέδου (αυτή του START),
        //     ό,τι στροφή κι αν έχει πάρει το ρομπότ. Στροφή (δεξί stick) μένει ίδια.
        //     Στο POV (fieldCentric = false) τα sticks είναι όπως κοιτάει το ρομπότ.
        //     Μπροστά = (cos h, sin h), δεξιά = (sin h, −cos h)  [h = heading(), + = αριστερά]
        if (fieldCentric) {
            double rad = Math.toRadians(heading());
            double c = Math.cos(rad), s = Math.sin(rad);
            double f = tForward * c - tStrafe * s;
            double r = tForward * s + tStrafe * c;
            tForward = f;
            tStrafe = r;
        }

        // 1β) κράτηση κατεύθυνσης όταν κινούμαστε χωρίς δεξί stick (π.χ. ευθεία ή strafe).
        //     Δεν ενεργεί όταν το HOME overlay αναλαμβάνει την κατεύθυνση.
        boolean translating = Math.abs(tStrafe) + Math.abs(tForward) > 0.02;
        if (MANUAL_HEADING_HOLD && translating && Math.abs(tTurn) < 0.02 && !(overlay && poseTargetSet)) {
            double headingErr = angleDiff(holdHeadingDeg, heading());   // + = πρέπει να στρίψει αριστερά
            tTurn = clip(-HEADING_SIGN * MANUAL_HEADING_KP * headingErr, MANUAL_HEADING_MAX);
        } else {
            holdHeadingDeg = heading();   // όταν στρίβουμε ή είμαστε ακίνητοι, νέα κατεύθυνση αναφοράς
        }

        // 2) όριο επιτάχυνσης/επιβράδυνσης: η εντολή φτάνει ομαλά, δεν πηδάει
        smStrafe  = slew(smStrafe,  tStrafe,  DRIVE_ACCEL_PER_S, DRIVE_DECEL_PER_S, dt);
        smForward = slew(smForward, tForward, DRIVE_ACCEL_PER_S, DRIVE_DECEL_PER_S, dt);
        smTurn    = slew(smTurn,    tTurn,    DRIVE_ACCEL_PER_S, DRIVE_DECEL_PER_S, dt);

        drive(smStrafe, smForward, smTurn);
    }

    // ---------------------------------------------------------------- αισθητήρες

    /** Γωνία σε μοίρες (αριστερά = θετικό, −180..+180). */
    public double heading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    /** Μηδενίζει ΜΟΝΟ τη γωνία του IMU. Για πλήρη επανεκκίνηση χρησιμοποίησε resetPose(). */
    public void resetHeading() {
        imu.resetYaw();
        lastPoseHeadingDeg = 0;
        holdHeadingDeg = 0;
    }

    /** Μέση θέση των 4 τροχών σε εκατοστά (μπρος-πίσω από το τελευταίο resetEncoders). */
    public double positionCm() {
        double sum = 0;
        for (int i = 0; i < 4; i++) sum += ENC_SIGN[i] * motors[i].getCurrentPosition();
        return sum / 4.0 / TICKS_PER_CM;
    }

    /** Μηδενίζει τους 4 encoders και την εσωτερική μέτρηση οδομετρίας. */
    public void resetEncoders() {
        for (int i = 0; i < motors.length; i++) {
            motors[i].resetEncoder();
            lastEnc[i] = 0;
        }
    }

    public int encoder(int index) {
        return ENC_SIGN[index] * motors[index].getCurrentPosition();
    }

    // ---------------------------------------------------------------- οδομετρία

    /** Θέση x (cm) στον χώρο: + = μπροστά όταν η γωνία ήταν 0. */
    public double xCm() { return poseX; }

    /** Θέση y (cm) στον χώρο: + = αριστερά όταν η γωνία ήταν 0. */
    public double yCm() { return poseY; }

    public double homeX() { return homeX; }
    public double homeY() { return homeY; }
    public double homeDeg() { return homeHeadingDeg; }
    public double targetX() { return targetX; }
    public double targetY() { return targetY; }
    public double targetDeg() { return targetHeadingDeg; }

    /** Απόσταση (cm) από το αποθηκευμένο HOME. */
    public double homeDistCm() {
        return Math.hypot(homeX - poseX, homeY - poseY);
    }

    /** Διαφορά γωνίας από το HOME (μοίρες, −180..+180). */
    public double homeHeadingErrDeg() {
        return angleDiff(homeHeadingDeg, heading());
    }

    /** Απόσταση (cm) από τον ενεργό στόχο (HOME ή pose hold). */
    public double targetDistCm() {
        return Math.hypot(targetX - poseX, targetY - poseY);
    }

    /** Διαφορά γωνίας από τον ενεργό στόχο (μοίρες). */
    public double targetHeadingErrDeg() {
        return angleDiff(targetHeadingDeg, heading());
    }

    /** true όταν ο ενεργός στόχος είναι μέσα στα όρια ανοχής. */
    public boolean isAtTarget() {
        return settled;
    }

    /**
     * Ενημερώνει τη θέση (x, y) από τους encoders και τη γωνία του IMU.
     * Κάλεσέ το σε ΚΑΘΕ κύκλο — και όταν το ρομπότ είναι ακίνητο ή το σπρώχνει κάποιος.
     * Η πρώτη κλήση μετά το INIT / resetPose() απλώς καταγράφει τη βάση.
     */
    public void updatePose() {
        double h = heading();
        double[] d = new double[4];

        if (!poseSeeded) {
            for (int i = 0; i < 4; i++) {
                lastEnc[i] = ENC_SIGN[i] * motors[i].getCurrentPosition();
                d[i] = 0;
            }
            poseSeeded = true;
            lastPoseHeadingDeg = h;
            holdHeadingDeg = h;
            return;
        }

        for (int i = 0; i < 4; i++) {
            int now = ENC_SIGN[i] * motors[i].getCurrentPosition();
            d[i] = (now - lastEnc[i]) / TICKS_PER_CM;
            lastEnc[i] = now;
        }

        // Κινηματική mecanum (με ENC_SIGN ρυθμισμένο ώστε μπροστά όλοι να αυξάνονται):
        // forward: FL+FR+BL+BR, δεξιά: FL−FR−BL+BR
        double dForward = (d[0] + d[1] + d[2] + d[3]) * 0.25;
        double dRight   = STRAFE_ENC_SIGN * (d[0] - d[1] - d[2] + d[3]) * 0.25;
        double dLeft    = -dRight * STRAFE_CM_SCALE;

        // Στροφή στο μέσο του διαστήματος για καλύτερη ακρίβεια σε καμπύλες
        double dh = angleDiff(h, lastPoseHeadingDeg);
        double mid = Math.toRadians(lastPoseHeadingDeg + dh * 0.5);
        double c = Math.cos(mid), s = Math.sin(mid);

        // Robot -> world: μπροστά = (c, s), αριστερά = (−s, c)
        poseX += dForward * c - dLeft * s;
        poseY += dForward * s + dLeft * c;

        lastPoseHeadingDeg = h;
    }

    // ---------------------------------------------------------------- κράτημα θέσης / HOME

    /** Αποθηκεύει την τωρινή θέση και γωνία ως HOME (η θέση στην οποία θα γυρνάει). */
    public void setHomeToCurrent() {
        updatePose();
        homeX = poseX;
        homeY = poseY;
        homeHeadingDeg = heading();
        targetX = homeX;
        targetY = homeY;
        targetHeadingDeg = homeHeadingDeg;
        poseTargetSet = true;
        settled = true;
        stallBoost = 0;
        debug = "OK";
    }

    /** Ενεργοποιεί/απενεργοποιεί τη διόρθωση πάνω σε κάθε drive() (παράλληλα με TeleOp). */
    public void setHomeOverlay(boolean on) {
        overlay = on;
        if (on && !poseTargetSet) setHomeToCurrent();
        if (on) {
            settled = true;      // ξεκίνα "ξεκούραστα": διορθώνει μόνο αν χρειαστεί
            stallBoost = 0;
        } else {
            stallBoost = 0;
            debug = "-";
        }
    }

    public boolean isHomeOverlay() { return overlay; }

    /**
     * Τρόπος οδήγησης:
     *   true  = FOV (field-centric): «μπροστά» στο stick = η κατεύθυνση του ρομπότ στο START
     *           (άξονας γηπέδου), ανεξάρτητα από το πού κοιτάει το ρομπότ.
     *   false = POV (robot-centric): «μπροστά» στο stick = όπως κοιτάει το ρομπότ.
     */
    public void setFieldCentric(boolean on) { fieldCentric = on; }

    public boolean isFieldCentric() { return fieldCentric; }

    /** Αλλάζει FOV <-> POV και επιστρέφει την νέα κατάσταση. */
    public boolean toggleFieldCentric() {
        fieldCentric = !fieldCentric;
        return fieldCentric;
    }

    /** Auto: κράτα την ΤΩΡΙΝΗ θέση + γωνία όσο δουλεύουν οι μηχανισμοί. */
    public void beginPoseHold() {
        updatePose();
        beginPoseHold(poseX, poseY, heading());
    }

    /** Auto: κράτα συγκεκριμένη απόλυτη θέση (x, y σε cm, deg σε μοίρες). */
    public void beginPoseHold(double x, double y, double deg) {
        targetX = x;
        targetY = y;
        targetHeadingDeg = deg;
        poseTargetSet = true;
        settled = true;
        stallBoost = 0;
        debug = "OK";
    }

    /** ο στόχος γίνεται πάλι το αποθηκευμένο HOME. */
    public void useHomeAsTarget() {
        targetX = homeX;
        targetY = homeY;
        targetHeadingDeg = homeHeadingDeg;
        poseTargetSet = true;
        settled = true;
        stallBoost = 0;
    }

    /**
     * Auto: ένα βήμα κρατήματος θέσης. Κάλεσέ το σε κάθε κύκλο των μηχανισμών/βολής.
     * Οδηγεί κατευθείαν τα μοτέρ (δεν περνάει από drive(), άρα δεν διπλασιάζεται η διόρθωση).
     *
     * @return true όταν θέση και γωνία είναι μέσα στα όρια ανοχής.
     */
    public boolean updatePoseHold() {
        double[] c = correction();
        driveRaw(c[0], c[1], c[2]);
        return settled;
    }

    /** Παλιό όνομα του updatePoseHold (συμβατότητα). */
    public boolean stepHome() {
        return updatePoseHold();
    }

    /**
     * Blocking επιστροφή στο HOME (Auto / δοκιμές). Σταματά μετά από HOME_TIMEOUT_S.
     */
    public boolean goToHome() {
        useHomeAsTarget();
        return goToTarget();
    }

    /** Blocking μετάβαση σε απόλυτη θέση (x, y cm, deg°) με οδομετρία. */
    public boolean goToPose(double x, double y, double deg) {
        beginPoseHold(x, y, deg);
        return goToTarget();
    }

    private boolean goToTarget() {
        ElapsedTime t = new ElapsedTime();
        // Μετάβαση: ξεκίνα "ενεργός" ώστε να πάει μέχρι το HOME_TOL και όχι μέχρι το HOME_REENGAGE
        settled = false;
        stallBoost = 0;
        stallRefDist = targetDistCm();
        correctTimer.reset();
        stallTimer.reset();

        boolean arrived = updatePoseHold();
        while (opMode.opModeIsActive() && !arrived && t.seconds() < HOME_TIMEOUT_S) {
            arrived = updatePoseHold();
            opMode.telemetry.addData("POSE", "στόχος (%.1f, %.1f, %.1f°)  τώρα (%.1f, %.1f, %.1f°)",
                    targetX, targetY, targetHeadingDeg, poseX, poseY, heading());
            opMode.telemetry.update();
            sleepQuietly(10);
        }
        mecanum.stop();
        resetSmoothing();
        return arrived;
    }

    /** Τι κάνει τώρα ο ελεγκτής θέσης (για telemetry). */
    public String poseDebug() { return debug; }

    /**
     * Υπολογίζει {strafe, forward, turn} προς τον στόχο.
     * - Νεκρή ζώνη επανενεργοποίησης (δεν κυνηγάει τον στόχο γύρω-γύρω)
     * - Kick στην εκκίνηση (σπάει η στατική τριβή)
     * - Stall boost αν δεν κουνιέται ενώ του δίνουμε ισχύ
     * - Creep κοντά στον στόχο (όχι overshoot)
     */
    private double[] correction() {
        double[] out = new double[]{0, 0, 0};
        if (!poseTargetSet) { debug = "-"; return out; }

        updatePose();
        double ex = targetX - poseX;
        double ey = targetY - poseY;
        double dist = Math.hypot(ex, ey);
        double dh = angleDiff(targetHeadingDeg, heading());

        boolean posOk = dist <= HOME_TOL_CM;
        boolean headOk = Math.abs(dh) <= HOME_TOL_DEG;

        if (posOk && headOk) {
            if (!settled) { settled = true; stallBoost = 0; }
            debug = "OK";
            return out;
        }

        boolean need = dist > HOME_REENGAGE_CM || Math.abs(dh) > HOME_REENGAGE_DEG;
        if (settled) {
            if (!need) { debug = "ζώνη"; return out; }   // μέσα στη νεκρή ζώνη: καμία ενέργεια
            settled = false;
            correctTimer.reset();
            stallTimer.reset();
            stallBoost = 0;
            stallRefDist = dist;
        }

        boolean kick = correctTimer.milliseconds() < HOME_KICK_MS;

        // ---- έλεγχος κολλήματος (μία φορά ανά παράθυρο HOME_STALL_S) ----
        // Αν σε αυτό το διάστημα πλησιάσαμε λιγότερο από HOME_STALL_MIN_PROGRESS_CM,
        // ανεβάζουμε σταδιακά την ισχύ. Αν προχωράμε, την κόβουμε σιγά-σιγά.
        if (stallTimer.seconds() > HOME_STALL_S) {
            double progress = stallRefDist - dist;
            if (progress < HOME_STALL_MIN_PROGRESS_CM) {
                stallBoost = Math.min(HOME_STALL_MAX, stallBoost + HOME_STALL_STEP);
            } else {
                stallBoost = Math.max(0, stallBoost - HOME_STALL_STEP);
            }
            stallRefDist = dist;
            stallTimer.reset();
        }

        // ---- μετάφραση ----
        double strafe = 0, forward = 0;
        if (!posOk) {
            double power = Math.min(HOME_MAX_POWER, dist * HOME_KP_PER_CM);
            power = Math.max(power, HOME_MIN_POWER);
            // Κοντά στον στόχο (μέσα στη ζώνη επανενεργοποίησης): ήπια ισχύς,
            // αρκεί να ξεπερνά λίγο την τριβή ώστε να μη χοροπηδάει γύρω από τον στόχο.
            if (dist <= HOME_CREEP_ZONE_CM) power = Math.max(HOME_CREEP_POWER, Math.min(power, HOME_MIN_POWER));
            power += stallBoost;

            // Αν λείπει πολλή στροφή, πρώτα στρίψε (μετάφραση με χαμηλή ισχύ)
            if (Math.abs(dh) > HOME_TURN_FIRST_DEG && !headOk) power *= 0.35;

            if (kick) power += HOME_KICK_POWER;
            power = Math.min(power, HOME_MAX_CORRECTION);

            double rad = Math.toRadians(heading());
            double c = Math.cos(rad), s = Math.sin(rad);
            double ux = ex / dist, uy = ey / dist;          // μονάδα σφάλματος (world, +y = αριστερά)
            double dirForward =  ux * c + uy * s;           // προβολή μπροστά
            double dirLeft    = -ux * s + uy * c;           // προβολή αριστερά
            forward = HOME_FORWARD_SIGN * dirForward * power;
            strafe  = HOME_STRAFE_SIGN  * dirLeft    * power;
        }

        // ---- στροφή ----
        double turn = 0;
        if (!headOk) {
            double mag = Math.min(HOME_TURN_MAX_POWER, Math.abs(dh) * HOME_HEADING_KP);
            mag = Math.max(mag, HOME_TURN_MIN_POWER);
            mag += stallBoost * 0.5;
            if (kick) mag += HOME_KICK_POWER * 0.5;
            mag = Math.min(mag, HOME_MAX_CORRECTION);
            turn = HOME_TURN_SIGN * -Math.signum(dh) * mag;   // + σφάλμα (πρέπει αριστερά) -> αρνητική ισχύς στροφής
        }

        debug = String.format("d=%.1fcm dh=%.1f° p=%.2f%s", dist, dh, Math.abs(forward) + Math.abs(strafe),
                stallBoost > 0 ? " BOOST" : "");
        out[0] = strafe;
        out[1] = forward;
        out[2] = turn;
        return out;
    }

    // ---------------------------------------------------------------- αυτόματες κινήσεις

    /** Ευθεία μπροστά (+) ή πίσω (−) τόσα εκατοστά, κρατώντας την κατεύθυνση. */
    public void driveCm(double cm) {
        updatePose();
        double start = positionCm();
        double target = start + cm;
        double targetHeading = heading();
        ElapsedTime t = new ElapsedTime();
        String result = "TIMEOUT: δεν έφτασε στον στόχο";

        while (opMode.opModeIsActive() && t.seconds() < DRIVE_TIMEOUT_S) {
            updatePose();
            double pos = positionCm();
            double err = target - pos;

            if (Math.abs(err) < DRIVE_TOL_CM) { result = "ΕΦΤΑΣΕ"; break; }
            if (Math.signum(err) != Math.signum(cm)) { result = "ΞΕΠΕΡΑΣΕ τον στόχο"; break; }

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

            // Αυτόνομη κίνηση: χωρίς overlay (δεν θέλουμε να μας γυρίζει πίσω)
            driveRaw(0, Math.signum(err) * power, turn);

            opMode.telemetry.addData("driveCm", "στόχος %.1f cm, διένυσε %.1f cm", cm, pos - start);
            opMode.telemetry.addData("Encoders FL/FR/BL/BR", "%d / %d / %d / %d",
                    encoder(0), encoder(1), encoder(2), encoder(3));
            opMode.telemetry.update();
        }
        stop();
        updatePose();

        opMode.telemetry.addData("driveCm", result);
        opMode.telemetry.addData("Διένυσε", "%.1f cm από %.1f", positionCm() - start, cm);
        opMode.telemetry.addData("Encoders FL/FR/BL/BR", "%d / %d / %d / %d",
                encoder(0), encoder(1), encoder(2), encoder(3));
        opMode.telemetry.update();
        sleepQuietly(150);
    }

    /** Πλάγια κίνηση ΔΕΞΙΑ (+) / ΑΡΙΣΤΕΡΑ (−) τόσα εκατοστά, κρατώντας την κατεύθυνση. */
    public void strafeCm(double cm) {
        updatePose();
        double startX = poseX, startY = poseY;
        double startHeading = heading();
        double rad = Math.toRadians(startHeading);
        double rightX = Math.sin(rad), rightY = -Math.cos(rad);   // μονάδα προς τα ΔΕΞΙΑ
        ElapsedTime t = new ElapsedTime();
        String result = "TIMEOUT: δεν έφτασε στον στόχο";

        while (opMode.opModeIsActive() && t.seconds() < DRIVE_TIMEOUT_S) {
            updatePose();
            double progress = (poseX - startX) * rightX + (poseY - startY) * rightY;
            double remaining = cm - progress;

            if (Math.abs(remaining) < DRIVE_TOL_CM) { result = "ΕΦΤΑΣΕ"; break; }
            if (Math.signum(remaining) != Math.signum(cm)) { result = "ΞΕΠΕΡΑΣΕ τον στόχο"; break; }

            double moved = progress * Math.signum(cm);
            if (t.seconds() > 0.7 && moved < 1.0) {
                result = "ΣΤΟΠ: δεν μετράει σωστά το πλάγιο (δες STRAFE_ENC_SIGN / HOME_STRAFE_SIGN)";
                break;
            }

            double power = DRIVE_MAX_POWER * Math.min(1.0, Math.abs(remaining) / SLOW_DOWN_CM);
            power = Math.max(power, DRIVE_MIN_POWER);
            power = Math.min(power, DRIVE_MIN_POWER + ACCEL_PER_S * t.seconds());

            double headingErr = angleDiff(startHeading, heading());
            double turn = clip(-HEADING_SIGN * HEADING_KP * headingErr, MAX_HEADING_TURN);
            double strafe = HOME_STRAFE_SIGN * (-Math.signum(remaining)) * power;

            driveRaw(strafe, 0, turn);

            opMode.telemetry.addData("strafeCm", "στόχος %.1f cm, διένυσε %.1f cm", cm, progress);
            opMode.telemetry.update();
        }
        stop();
        updatePose();

        double progress = (poseX - startX) * rightX + (poseY - startY) * rightY;
        opMode.telemetry.addData("strafeCm", result);
        opMode.telemetry.addData("Διένυσε", "%.1f cm από %.1f", progress, cm);
        opMode.telemetry.update();
        sleepQuietly(150);
    }

    /** Στροφή σε απόλυτη γωνία (μοίρες, αριστερά = +). */
    public void turnToHeading(double targetDeg) {
        ElapsedTime t = new ElapsedTime();
        while (opMode.opModeIsActive() && t.seconds() < TURN_TIMEOUT_S) {
            updatePose();
            double err = angleDiff(targetDeg, heading());   // + = πρέπει να στρίψει αριστερά
            if (Math.abs(err) < TURN_TOL_DEG) break;

            double power = Math.min(TURN_MAX_POWER, TURN_MIN_POWER + TURN_KP * Math.abs(err));
            driveRaw(0, 0, -HEADING_SIGN * Math.signum(err) * power);
        }
        stop();
        updatePose();
        sleepQuietly(150);
    }

    /** Στροφή κατά τόσες μοίρες από την τωρινή γωνία (αριστερά = +). */
    public void turnDeg(double deg) {
        turnToHeading(heading() + deg);
    }

    /** Πλήρες reset: μηδενίζει encoders, γωνία IMU, θέση (0,0) και HOME. */
    public void resetPose() {
        resetEncoders();
        imu.resetYaw();
        poseX = 0;
        poseY = 0;
        lastPoseHeadingDeg = 0;
        holdHeadingDeg = 0;
        poseSeeded = true;
        homeX = 0;
        homeY = 0;
        homeHeadingDeg = 0;
        targetX = 0;
        targetY = 0;
        targetHeadingDeg = 0;
        poseTargetSet = true;
        settled = true;
        stallBoost = 0;
    }

    /** sleep χωρίς checked exception (το sleep του FTC SDK πετάει InterruptedException). */
    private static void sleepQuietly(long ms) {
        try { Thread.sleep(ms); } catch (InterruptedException e) { Thread.currentThread().interrupt(); }
    }

    // ---------------------------------------------------------------- βοηθητικά

    public static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0 : value;
    }

    /**
     * Stick -> ισχύς με συνεχές deadzone και καμπύλη STICK_CURVE.
     * Ακριβώς στο όριο του deadzone βγαίνει 0 (χωρίς άλμα), στο τέρμα βγαίνει ±1.
     */
    public static double stick(double value) {
        double a = Math.abs(value);
        if (a < STICK_DEADZONE) return 0;
        double scaled = Math.min(1.0, (a - STICK_DEADZONE) / (1.0 - STICK_DEADZONE));
        double curved = (1.0 - STICK_CURVE) * scaled + STICK_CURVE * scaled * scaled * scaled;
        return Math.copySign(curved, value);
    }

    /** Περιορίζει πόσο γρήγορα αλλάζει μια εντολή: accel όταν μεγαλώνει, decel όταν μικραίνει. */
    private static double slew(double current, double target, double accel, double decel, double dt) {
        if (accel <= 0 || decel <= 0) return target;            // φίλτρο απενεργοποιημένο
        double rate = Math.abs(target) >= Math.abs(current) ? accel : decel;
        double maxStep = rate * dt;
        double delta = target - current;
        if (Math.abs(delta) <= maxStep) return target;
        return current + Math.signum(delta) * maxStep;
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

    private static double clipUnit(double v) {
        return Math.max(-1.0, Math.min(1.0, v));
    }
}
