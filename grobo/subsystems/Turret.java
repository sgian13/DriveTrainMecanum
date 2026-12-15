package org.firstinspires.ftc.teamcode.grobo.subsystems;

import static org.firstinspires.ftc.teamcode.grobo.RobotConfig.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * TURRET: περιστρέφει ΟΛΟ το shooter ώστε να κοιτάει ΣΥΝΕΧΕΙΑ το HIVE
 * (το scorable CELL της συμμαχίας μας, που βλέπει η Vision), όπου κι αν είναι το ρομπότ.
 *
 * Πώς δουλεύει:
 *   1. Η κάμερα δίνει το bearing του HIVE ως προς αυτό που κοιτάει η κάμερα.
 *   2. Με το heading του IMU υπολογίζεται η διεύθυνση του HIVE στον ΧΩΡΟ (worldTargetDeg).
 *   3. Η επιθυμητή γωνία του turret = worldTargetDeg − heading(ρομποτ).
 *      Δηλαδή, όταν στρίβει το ρομπότ, το turret αντιστρέφει ακαριαία με το γυροσκόπιο.
 *   4. Όταν η κάμερα βλέπει HIVE, ο στόχος διορθώνεται σιγά-σιγά (για μετακίνηση/λάθη).
 *      Όταν δεν βλέπει, κρατάει την τελευταία γνωστή διεύθυνση (δεν χάνεται).
 *
 * ΔΥΟ ΕΠΙΛΟΓΕΣ HARDWARE (RobotConfig: TURRET_USE_SERVO):
 *
 *   ΜΟΤΕΡ με encoder (TURRET_USE_SERVO = false, "turretMotor"):
 *     Ελεγκτής θέσης κλειστού βρόχου (P + D + feed-forward στροφής) με τον encoder.
 *     Δουλεύει και σε ελεύθερο δακτύλιο 360° (TURRET_CONTINUOUS = true).
 *
 *   SERVO θέσης (TURRET_USE_SERVO = true, "turretServo"):
 *     ΔΕΝ χρειάζεται encoder: το servo κρατάει μόνο του τη γωνία και εμείς του δίνουμε
 *     απευθείας θέση 0..1 από τη γωνία-στόχο. Το feed-forward γίνεται αυτόματα (νέα θέση
 *     σε κάθε κύκλο). ΜΕΙΟΝΕΚΤΗΜΑΤΑ: (α) η διαδρομή είναι όσο το εύρος του servo
 *     (π.χ. 270° -> ±135° γύρω από το μπροστά), όχι 360° ελεύθερα, και
 *     (β) το servo έχει δική του μέγιστη ταχύτητα, οπότε σε γρήγορη στροφή του ρομπότ
 *     το turret μένει πίσω προσωρινά. ΔΕΝ δουλεύει με servo συνεχούς περιστροφής
 *     (continuous rotation) γιατί εκείνο δεν κρατάει θέση και δεν έχει ανάδραση γωνίας.
 *
 * Ρυθμίσεις: RobotConfig -> TURRET_* / M_TURRET / S_TURRET / CAMERA_ON_TURRET.
 * Αν το hardware δεν υπάρχει στο configuration, η κλάση απλώς δεν κάνει τίποτα.
 *
 *   robot.turret.update();   σε κάθε κύκλο του TeleOp, ΜΕΤΑ το robot.vision.update()
 *   robot.turret.status()    για telemetry
 */
public class Turret {

    private final DcMotorEx motor;   // μοτέρ (ή null αν είναι servo)
    private final Servo     servo;   // servo (ή null αν είναι μοτέρ)
    private final Drive drive;
    private final Vision vision;

    private boolean enabled = true;
    private boolean haveWorldTarget = false;   // έχει δει τουλάχιστον μία φορά HIVE;
    private double worldTargetDeg = 0;         // διεύθυνση HIVE στον χώρο (+ = αριστερά)
    private double targetDeg = 0;              // επιθυμητή γωνία turret ως προς το μπροστινό του ρομπότ

    // ----- μοτέρ -----
    private double lastAngle = 0;
    private double lastHeading = 0;
    private double filteredRate = 0;
    private double filteredHeadingRate = 0;
    private final ElapsedTime timer = new ElapsedTime();

    // ----- servo -----
    private double servoMinDeg = 0, servoMaxDeg = 0;   // διαθέσιμο εύρος γύρω από το μπροστά
    private double servoAngleDeg = 0;                  // τελευταία γωνία-στόχος που στάλθηκε στο servo

    public Turret(LinearOpMode opMode, Drive drive, Vision vision) {
        this.drive = drive;
        this.vision = vision;

        // Διάλεξε hardware: η προτίμηση ορίζεται από το TURRET_USE_SERVO, αλλά αν αυτό
        // που προτιμάς δεν υπάρχει στο configuration, χρησιμοποιεί αυτόματα το άλλο (αν υπάρχει).
        boolean useServo = TURRET_USE_SERVO;
        Servo s = opMode.hardwareMap.tryGet(Servo.class, S_TURRET);
        DcMotorEx m = opMode.hardwareMap.tryGet(DcMotorEx.class, M_TURRET);
        if (useServo && s == null && m != null) useServo = false;
        if (!useServo && m == null && s != null) useServo = true;
        servo = useServo ? s : null;
        motor = useServo ? null : m;

        if (motor != null) {
            // κατεύθυνση FORWARD (default): το πρόσημο το βάζει το TURRET_DIRECTION
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            // μηδένισμα encoder στο INIT: encoder 0 = το shooter είναι στραμμένο όπως είναι τώρα
            // (ιδανικά ΜΠΡΟΣΤΑ -> TURRET_ZERO_OFFSET_DEG = 0)
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setPower(0);
        }

        if (servo != null) {
            // ποια γωνία (ως προς το μπροστά) αντιστοιχεί στις θέσεις 0 και 1 του servo
            double dir = TURRET_SERVO_REVERSED ? -1.0 : 1.0;
            double a0 = dir * (0.0 - TURRET_SERVO_FORWARD_POS) * TURRET_SERVO_RANGE_DEG;
            double a1 = dir * (1.0 - TURRET_SERVO_FORWARD_POS) * TURRET_SERVO_RANGE_DEG;
            servoMinDeg = Math.min(a0, a1);
            servoMaxDeg = Math.max(a0, a1);
            servo.setPosition(clamp(TURRET_SERVO_FORWARD_POS, 0.0, 1.0));
        }

        lastHeading = drive.heading();
        lastAngle = TURRET_ZERO_OFFSET_DEG;   // encoder μηδενίστηκε μόλις -> 0 + offset
        timer.reset();
    }

    public boolean isAvailable() { return motor != null || servo != null; }
    public boolean isEnabled()   { return enabled; }
    public boolean isServoMode() { return servo != null; }

    /** ON/OFF (π.χ. για δοκιμές). Όταν OFF, το μοτέρ μένει με φρένο και το servo κρατάει τη θέση του. */
    public void setEnabled(boolean on) {
        enabled = on;
        if (!on && motor != null) setPower(0);
    }

    /** Ξεχνάει τον στόχο: το turret γυρίζει/μένει μπροστά μέχρι να ξαναδεί HIVE. */
    public void resetTarget() {
        haveWorldTarget = false;
    }

    /** Τρέχουσα γωνία turret ως προς το μπροστινό του ρομπότ (+ = αριστερά). 0 = μπροστά. */
    public double angleDeg() {
        if (servo != null) return servoAngleDeg;
        if (motor != null) {
            return TURRET_ZERO_OFFSET_DEG
                    + TURRET_DIRECTION * motor.getCurrentPosition() * 360.0 / TURRET_TICKS_PER_REV;
        }
        return 0;
    }

    /** Επιθυμητή γωνία turret ως προς το μπροστινό του ρομπότ (+ = αριστερά). */
    public double targetDeg() { return targetDeg; }

    /** Ενημέρωση: κάλεσέ το σε ΚΑΘΕ κύκλο του TeleOp, μετά το robot.vision.update(). */
    public void update() {
        if (motor == null && servo == null) return;

        double dt = Math.max(timer.seconds(), 0.001);
        timer.reset();

        double heading = drive.heading();
        double angle = angleDeg();

        double turretRate  = Drive.angleDiff(angle, lastAngle) / dt;       // μοίρες/δευτ.
        double headingRate = Drive.angleDiff(heading, lastHeading) / dt;   // μοίρες/δευτ.
        filteredRate = 0.75 * filteredRate + 0.25 * turretRate;
        filteredHeadingRate = 0.75 * filteredHeadingRate + 0.25 * headingRate;
        lastAngle = angle;
        lastHeading = heading;

        // 1) Νέος στόχος από την κάμερα. Όσο το ρομπότ στρίβει γρήγορα, η κάμερα
        //    "αργεί" (θολώνει), γι' αυτό τότε κρατάμε τη διεύθυνση μόνο με το IMU.
        if (vision.seesTarget() && Math.abs(headingRate) < TURRET_UPDATE_MAX_RATE_DPS) {
            double camYaw = heading + CAMERA_YAW_OFFSET_DEG + (CAMERA_ON_TURRET ? angle : 0.0);
            double measuredWorld = camYaw + vision.bearing();   // + = αριστερά
            if (!haveWorldTarget) {
                worldTargetDeg = measuredWorld;
                haveWorldTarget = true;
            } else {
                worldTargetDeg += TURRET_VISION_ALPHA * Drive.angleDiff(measuredWorld, worldTargetDeg);
            }
        }

        // 2) Επιθυμητή γωνία turret ως προς το ρομπότ
        double desired;
        if (servo != null) {
            // SERVO: θέση απευθείας. Διάλεξε την ισοδύναμη γωνία (rel + 360k) που
            // είναι μέσα στη διαδρομή του servo και πιο κοντά στην τρέχουσα.
            double rel = haveWorldTarget ? Drive.angleDiff(worldTargetDeg, heading) : 0.0;
            desired = nearestReachable(rel, angle);
            targetDeg = desired;
            if (!enabled) return;   // μένει εκεί που είναι

            double dir = TURRET_SERVO_REVERSED ? -1.0 : 1.0;
            double pos = TURRET_SERVO_FORWARD_POS + dir * desired / TURRET_SERVO_RANGE_DEG;
            servo.setPosition(clamp(pos, 0.0, 1.0));
            servoAngleDeg = desired;
            return;
        }

        // ΜΟΤΕΡ:
        if (haveWorldTarget) {
            double rel = Drive.angleDiff(worldTargetDeg, heading);   // [-180, 180]
            if (TURRET_CONTINUOUS) {
                // πλησιέστερη ισοδύναμη γωνία: δεν γυρνάει άσκοπα 360° όταν περνάει το ±180
                desired = angle + Drive.angleDiff(rel, angle);
            } else {
                desired = clamp(rel, TURRET_MIN_DEG, TURRET_MAX_DEG);
            }
        } else {
            // δεν έχει δει ποτέ HIVE: μπροστά (ή μέσα στα όρια)
            desired = TURRET_CONTINUOUS ? angle + Drive.angleDiff(0, angle) : clamp(0, TURRET_MIN_DEG, TURRET_MAX_DEG);
        }
        if (!TURRET_CONTINUOUS) desired = clamp(desired, TURRET_MIN_DEG, TURRET_MAX_DEG);
        targetDeg = desired;

        // 3) Ελεγκτής θέσης
        if (!enabled) { setPower(0); return; }

        double err = targetDeg - angle;
        double pTerm = 0;
        if (Math.abs(err) >= TURRET_TOL_DEG) {
            pTerm = TURRET_KP * err - TURRET_KD * filteredRate;
            if (Math.abs(pTerm) < TURRET_MIN_POWER) {
                pTerm = Math.signum(err) * TURRET_MIN_POWER;
            }
        }
        // Feed-forward: στρίβει το ρομπότ αριστερά (+rate) -> το turret πρέπει να γυρίσει δεξιά (-)
        double ff = -TURRET_TURN_FF * filteredHeadingRate / TURRET_MAX_SPEED_DPS;
        double power = clamp(ff + pTerm, -TURRET_MAX_POWER, TURRET_MAX_POWER);
        if (Math.abs(power) < 0.01) power = 0;
        setPower(power);
    }

    /** Σβήνει το μοτέρ (φρένο). Χρησιμοποιείται στο stopAll(). */
    public void stop() {
        enabled = false;
        if (motor != null) setPower(0);
    }

    public String status() {
        String state = !enabled ? "OFF" : (haveWorldTarget ? "στόχος" : "μπροστά");
        String seen = vision.seesTarget() ? "βλέπει hive" : "χωρίς θέα";
        if (servo != null) {
            return String.format("servo %.1f° -> %.1f° [%.0f°..%.0f°] (%s, %s)",
                    servoAngleDeg, targetDeg, servoMinDeg, servoMaxDeg, state, seen);
        }
        if (motor != null) {
            return String.format("μοτέρ %.1f° -> %.1f° (%s, %s)", angleDeg(), targetDeg, state, seen);
        }
        return "δεν βρέθηκε '" + M_TURRET + "' ή '" + S_TURRET + "' στο configuration";
    }

    // ---------------------------------------------------------------- εσωτερικά

    /**
     * Για servo: από τη σχετική γωνία rel ([-180,180]) διάλεξε την ισοδύναμη rel+360k
     * που είναι μέσα στο [servoMinDeg, servoMaxDeg] και πιο κοντά στην τρέχουσα γωνία.
     * Αν καμία δεν χωράει, πήγαινε στο πλησιέστερο άκρο της διαδρομής.
     */
    private double nearestReachable(double rel, double current) {
        double best = Double.NaN;
        double bestCost = Double.MAX_VALUE;
        boolean foundInside = false;
        for (int k = -1; k <= 1; k++) {
            double c = rel + 360.0 * k;
            if (c >= servoMinDeg - 1e-6 && c <= servoMaxDeg + 1e-6) {
                double cost = Math.abs(c - current);
                if (!foundInside || cost < bestCost) { foundInside = true; best = clamp(c, servoMinDeg, servoMaxDeg); bestCost = cost; }
            }
        }
        if (foundInside) return best;
        // καμία ισοδύναμη μέσα στα όρια: πλησιέστερο άκρο
        best = clamp(rel, servoMinDeg, servoMaxDeg);
        return best;
    }

    /** power + = στρέφει το turret ΑΡΙΣΤΕΡΑ (αύξηση γωνίας). */
    private void setPower(double power) {
        if (motor != null) motor.setPower(TURRET_DIRECTION * power);
    }

    private static double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}
