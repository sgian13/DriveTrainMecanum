package org.firstinspires.ftc.teamcode.grobo;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

/*
 * ΡΥΘΜΙΣΕΙΣ ΡΟΜΠΟΤ
 * ================
 * ΟΛΕΣ οι παράμετροι του ρομπότ σε ΕΝΑ σημείο.
 * Αν αλλάξει κάτι στο ρομπότ (όνομα μοτέρ, ρόδες, θέση Hub, ρυθμίσεις),
 * το αλλάζετε ΕΔΩ και ισχύει σε όλα τα προγράμματα.
 */
public final class RobotConfig {

    private RobotConfig() {}   // δεν φτιάχνουμε αντικείμενα, μόνο σταθερές

    // ===================== ΟΝΟΜΑΤΑ ΣΤΟ CONFIGURATION (Driver Station) =====================
    // Σασί
    public static final String M_FRONT_LEFT  = "leftFMotor";
    public static final String M_FRONT_RIGHT = "rightFMotor";
    public static final String M_BACK_LEFT   = "leftBMotor";
    public static final String M_BACK_RIGHT  = "rightBMotor";

    // Μηχανισμοί (DC μοτέρ)
    public static final String M_INTAKE          = "intakeMotor";         // Intake
    public static final String M_BOX             = "boxMotor";         // Box
    public static final String M_FLYWHEEL_NECTAR = "ShooterNectar";  // Shooter Nectar
    public static final String M_FLYWHEEL_POLLEN = "ShooterPollen";  // Shooter Pollen
    public static final String M_TURRET          = "turretMotor";    // Περιστροφή turret (μοτέρ με encoder)

    // Servo (θέσης)
    public static final String S_FLOWER_NECTAR   = "ServoFlowerNectar";  // Flower Nectar
    public static final String S_FLOWER_POLLEN   = "ServoFlowerPollen";  // Flower Pollen
    public static final String S_NECTAR    = "ServoShooterNectar";  // Servo Shooter Nectar
    public static final String S_POLLEN    = "ServoShooterPollen";  // Servo Shooter Pollen
    public static final String S_INTAKE    = "ServoIntake";         // Servo Intake
    public static final String S_TURRET    = "turretServo";         // Περιστροφή turret (αν γίνει με servo)

    // Αισθητήρες
    public static final String WEBCAM   = "Webcam 1";
    public static final String IMU_NAME = "imu";

    // ===================== ΘΕΣΗ CONTROL HUB (για το γυροσκόπιο) =====================
    // Προς τα πού κοιτάει το λογότυπο REV και προς τα πού οι θύρες USB.
    public static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.RIGHT;

    // ===================== ΣΑΣΙ =====================
    public static final double TICKS_PER_REV     = 560;   // HD Hex + 20:1 = 560 | + 40:1 = 1120
    public static final double WHEEL_DIAMETER_CM = 7.5;   // REV mecanum 75 mm
    public static final double GEAR_RATIO        = 1.0;   // γρανάζια/αλυσίδα μετά το κιβώτιο, αλλιώς 1
    public static final double CALIBRATION       = 1.0;   // π.χ. 50.0 / 47.0 αν ζήτησες 50 και πήγε 47

    public static final double TICKS_PER_CM =
            TICKS_PER_REV * GEAR_RATIO / (Math.PI * WHEEL_DIAMETER_CM) * CALIBRATION;

    // Πρόσημο encoder: FL, FR, BL, BR. Σπρώχνοντας μπροστά πρέπει όλοι να ΑΥΞΑΝΟΝΤΑΙ.
    public static final int[] ENC_SIGN = {1, -1, 1, -1};

    // Κράτηση κατεύθυνσης στην χειροκίνητη οδήγηση: όταν κινείς (π.χ. ΠΛΑΓΙΑ) χωρίς δεξί stick,
    // το γυροσκόπιο κρατάει σταθερή την κατεύθυνση ώστε το strafe να μην στρίβει μόνο του.
    public static final boolean MANUAL_HEADING_HOLD = true;
    public static final double  MANUAL_HEADING_KP   = 0.02;
    public static final double  MANUAL_HEADING_MAX  = 0.25;

    // ===================== ΧΕΙΡΟΚΙΝΗΤΗ ΟΔΗΓΗΣΗ =====================
    public static final double STICK_DEADZONE = 0.08;
    // Αργή κίνηση ακρίβειας (κράτα LB στο gamepad 1): ποσοστό της κανονικής ισχύος
    public static final double STICK_DEADZONE = 0.08;
    // ΟΜΑΛΗ ΑΠΟΔΟΣΗ STICK (smooth drive):
    // Καμπύλη: 0 = γραμμικό, 1 = τελείως κυβικό. Με 0.35 οι μικρές κινήσεις του stick
    // γίνονται πιο ήπιες/ακριβείς και οι μεγάλες παραμένουν δυνατές.
    public static final double STICK_CURVE = 0.35;
    // Πόσο γρήγορα αλλάζει η ισχύς (μονάδες ανά δευτερόλεπτο, 0..1 = πλήρης ισχύς).
    // Μεγαλύτερο = πιο άμεσο, μικρότερο = πιο "βαρύ"/ομαλό. 0 = χωρίς φίλτρο.
    public static final double DRIVE_ACCEL_PER_S = 5.0;   // όταν σπρώχνεις το stick
    public static final double DRIVE_DECEL_PER_S = 9.0;   // όταν το αφήνεις (πιο γρήγορο = σταματά άμεσα)
    public static final double SLOW_DRIVE = 0.30;   // κίνηση μπρος-πίσω / πλάγια
    public static final double SLOW_TURN  = 0.30;   // στροφή
    // true = ΕΝΑ χειριστήριο: όλα στο gamepad 1 (RT βολή, LT/A intake, Y/B flywheels, DPAD box)
    // false = δύο χειριστήρια: μηχανισμοί στο gamepad 2 (όπως πριν)
    public static final boolean SINGLE_GAMEPAD = false;

    // ===================== ΚΙΝΗΣΗ ΣΕ ΑΠΟΣΤΑΣΗ (driveCm) =====================
    public static final double DRIVE_MAX_POWER = 0.5;
    public static final double DRIVE_MIN_POWER = 0.12;
    public static final double SLOW_DOWN_CM    = 20;
    public static final double ACCEL_PER_S     = 1.5;
    public static final double DRIVE_TOL_CM    = 0.5;
    public static final double DRIVE_TIMEOUT_S = 5;

    // Ευθεία κίνηση με γυροσκόπιο
    public static final double HEADING_KP       = 0.02;
    public static final double MAX_HEADING_TURN = 0.25;
    public static final double HEADING_SIGN     = 1.0;   // αν στρίβει περισσότερο αντί να ισιώνει -> -1

    // ===================== ΣΤΡΟΦΗ ΣΕ ΓΩΝΙΑ (turnToHeading) =====================
    public static final double TURN_KP        = 0.01;
    public static final double TURN_MIN_POWER = 0.08;
    public static final double TURN_MAX_POWER = 0.45;
    public static final double TURN_TOL_DEG   = 1.0;
    public static final double TURN_TIMEOUT_S = 3;

    // ===================== ΟΔΟΜΕΤΡΙΑ + ΕΠΙΣΤΡΟΦΗ ΣΕ ΘΕΣΗ (HOME) =====================
    // Pose (x = μπροστά, y = αριστερά, θ = γωνία) από τους 4 encoders + IMU.
    // Δουλεύει και όταν ΣΠΡΩΧΝΟΥΜΕ το ρομπότ με το χέρι: οι encoders γυρνάνε,
    // η οδομετρία το καταλαβαίνει και ο ελεγκτής το φέρνει ΠΙΣΩ στην ίδια θέση.
    // BACK  = αποθήκευση της τωρινής θέσης ως HOME
    // START = κράτα (ή ON/OFF στο test) -> επιστροφή/κράτημα στο HOME
    public static final double HOME_TOL_CM        = 0.8;    // μέσα σε αυτή την απόσταση = "έφτασε"
    public static final double HOME_TOL_DEG       = 1.5;
    public static final double HOME_MAX_POWER     = 0.45;
    public static final double HOME_MIN_POWER     = 0.12;   // ξεπερνάει την τριβή ηρεμίας
    public static final double HOME_KP_PER_CM     = 0.03;   // ισχύς ανά cm σφάλματος
    public static final double HOME_HEADING_KP    = 0.02;   // ισχύς ανά μοίρα σφάλματος γωνίας
    public static final double HOME_TIMEOUT_S     = 8.0;    // μόνο για την blocking goToPose/returnHome
    // Πρόσημο πλάγιας εντολής: το Drive.drive() δέχεται strafe + = ΔΕΞΙΑ,
    // ενώ η οδομετρία μετράει y + = ΑΡΙΣΤΕΡΑ, γι' αυτό -1.
    // Αν στο strafe test το ρομπότ φεύγει αντίθετα από τον στόχο -> βάλε +1.
    public static final double HOME_STRAFE_SIGN   = -1.0;
    // Πρόσημο οδομετρίας πλάγια: σπρώξε το ρομπότ ΑΡΙΣΤΕΡΑ στο DriveTest.
    // Το poseY πρέπει να ΑΥΞΑΝΕΤΑΙ. Αν μειώνεται -> βάλε -1.
    public static final double STRAFE_ENC_SIGN    = 1.0;
    // Κλίμακα πλάγιας οδομετρίας: τα mecanum διανύουν λιγότερα cm πλάγια απ' όσα δείχνουν οι encoders.
    // Σπρώξε το ρομπότ 50 cm ΑΡΙΣΤΕΡΑ: αν το yCm δείχνει 60 -> βάλε 50/60 = 0.83. Αρχικά 1.0.
    public static final double STRAFE_CM_SCALE    = 1.0;

    // ===================== ΚΑΜΕΡΑ =====================
    public static final boolean USE_MANUAL_EXPOSURE = true;
    public static final int     EXPOSURE_MS         = 6;
    public static final int     CAMERA_GAIN         = 250;
    public static final int     DECIMATION          = 2;     // αν δεν βλέπει από μακριά -> 1
    public static final double  VISION_FILTER_ALPHA = 0.5;

    // ===================== ΣΗΜΑΔΕΜΑ ΣΤΟ CELL =====================
    public static final double  AIM_BEARING_TOL_DEG = 1.5;
    public static final boolean AIM_USE_RANGE       = true;
    public static final double  AIM_TARGET_RANGE_CM = 120.0;  // απόσταση όπου ευστοχεί ο shooter
    public static final double  AIM_RANGE_TOL_CM    = 4.0;

    public static final double AIM_TURN_KP  = 0.012, AIM_TURN_KS  = 0.10, AIM_TURN_MAX  = 0.35;
    public static final double AIM_DRIVE_KP = 0.010, AIM_DRIVE_KS = 0.06, AIM_DRIVE_MAX = 0.45;
    public static final double AIM_TURN_SIGN  = 1.0;
    public static final double AIM_DRIVE_SIGN = 1.0;
    public static final double AIM_SLEW_PER_SEC = 2.0;

    // Κάθετα στο CELL: true = κινείται ΠΛΑΓΙΑ μέχρι το yaw του tag ≈ 0
    //                  false = όπως πριν (το πλάγιο το κάνει ο οδηγός)
    public static final boolean AIM_SQUARE_TO_TAG = true;
    public static final double  AIM_YAW_TOL_DEG   = 3.0;
    public static final double  AIM_STRAFE_KP = 0.015, AIM_STRAFE_KS = 0.10, AIM_STRAFE_MAX = 0.35;  // ανά μοίρα yaw
    public static final double  AIM_STRAFE_SIGN = -1.0;   // αν το yaw ΜΕΓΑΛΩΝΕΙ ενώ κινείται πλάγια -> -1

    // ===================== INTAKE =====================
    public static final double  INTAKE_POWER         = 0.8;   // μάζεμα
    public static final double  INTAKE_REVERSE_POWER = 0.4;   // ανάποδο
    public static final boolean INTAKE_REVERSED      = false;

    // Servo του intake (θέσης, 0..1) - βρείτε τις σωστές τιμές με δοκιμές
    public static final double INTAKE_SERVO_RANGE_DEG  = 270.0;  // REV Smart Servo
    // ΔΙΟΡΘΩΣΗ Y/B: και οι δύο θέσεις μετακινήθηκαν προς τα μεγαλύτερες μοίρες.
    // - Το B (κάτω/μπροστά) σταματούσε νωρίς στις 240° -> 258° -> τώρα 268° (+10° ακόμα).
    // - Το Y (πάνω/πίσω) πήγαινε πολύ πίσω στις 90° -> τώρα 112°.
    // START και REST πρέπει να μένουν ΙΔΙΑ, αλλιώς το servo θα πηδάει στο init.
    // Αν χρειάζεται ακόμα ρύθμιση, αλλάξτε ΜΟΝΟ τη μία θέση κάθε φορά, κατά 5-10°.
    public static final double INTAKE_SERVO_ACTIVE_DEG = 270.0;  // B: κατεβαίνει στις 268° (ήταν 240°)
    public static final double INTAKE_SERVO_START_DEG  = 105.0;   // εκκίνηση: πάνω (ήταν 90°)
    public static final double INTAKE_SERVO_REST_DEG   = 105.0;   // Y: γυρίζει πάνω (ήταν 90°)
    public static final boolean INTAKE_SERVO_REVERSED  = false;

    // ===================== BOX =====================
    public static final double  BOX_POWER    = 0.5;
    public static final boolean BOX_REVERSED = false;

    // --- Οι 3 θέσεις ύψους (σε εκατοστά) ---
    // ΘΕΣΗ 0 = τέρμα κάτω, ΘΕΣΗ 1 = 35 cm, ΘΕΣΗ 2 = 57 cm.
    // Αν το τέρμα κάτω δεν είναι 0 cm, άλλαξε μόνο το BOX_POS_CM[0].
    public static final double[] BOX_POS_CM   = {0.0, 35.0, 66.5};
    public static final String[] BOX_POS_NAME = {"ΚΑΤΩ", "ΜΕΣΗ", "ΠΑΝΩ"};

    // --- Μετατροπή encoder -> εκατοστά ---
    // Ticks που δίνει ο encoder του boxMotor σε ΜΙΑ περιστροφή του άξονα:
    // goBILDA 5202: 5.2:1 = 142.5 | 13.7:1 = 384.5 | 19.2:1 = 537.7
    // goBILDA 5203: 26.9:1 = 751.8 | 50.9:1 = 1425.1
    public static final double BOX_TICKS_PER_REV = 384.5;
    public static final double BOX_GEAR_RATIO    = 1.0;
    // Διάμετρος (cm) του τυμπάνου/τροχαλίας που τυλίγει τον ιμάντα ή το σκοινί.
    public static final double BOX_DRUM_DIAMETER_CM = 4.0;
    // Διόρθωση μετά από μέτρηση με χάρακα (το βγάζει το "GRoboFTCTest - Box").
    public static final double BOX_CALIBRATION = 1.0;
    public static final double BOX_TICKS_PER_CM =
            BOX_TICKS_PER_REV * BOX_GEAR_RATIO / (Math.PI * BOX_DRUM_DIAMETER_CM) * BOX_CALIBRATION;

    // 1 = τα ticks ΑΥΞΑΝΟΝΤΑΙ όταν ο box ανεβαίνει, -1 = μειώνονται.
    public static final int BOX_UP_SIGN = 1;
    // Ύψος στο οποίο μηδενίζεται ο encoder στο INIT (συνήθως τέρμα κάτω = 0).
    public static final double BOX_HOME_CM = 0.0;
    // Απόσταση (cm) μέσα στην οποία θεωρείται ότι έφτασε στη θέση.
    public static final double BOX_TOL_CM = 0.8;

    // ===================== SHOOTERS (κοινά) =====================
    public static final double  FLYWHEEL_TICKS_PER_REV = 75.6  ;   // 28 χωρις και 28*2.7 (αναλογια γραναζιων)
    public static final double  FLYWHEEL_RPM_TOL       = 100;  // "έτοιμος" = ±100 RPM
    // Βάλτε τις τιμές που έβγαλε το "RPM - RPM Tester"
    public static final double  FLYWHEEL_F = 11.7;
    public static final double  FLYWHEEL_P = 1.2;
    // Η βολή γίνεται μόνο όταν το flywheel έχει φτάσει στις στροφές
    public static final boolean FIRE_ONLY_WHEN_READY = true;

    // ===================== SHOOTER NECTAR =====================
    public static final double  NECTAR_RPM               = 2700;
    public static final boolean NECTAR_FLYWHEEL_REVERSED = false;
    public static final double  NECTAR_FLOWER_POWER      = 1.0;
    public static final boolean NECTAR_FLOWER_REVERSED   = false;
    public static final double  NECTAR_SERVO_REST        = 0.0;   // θέση ηρεμίας (0..1)
    public static final double  NECTAR_SERVO_PUSH        = 0.5;   // θέση που σπρώχνει (0..1)

    // ===================== SHOOTER POLLEN =====================
    public static final double  POLLEN_RPM               = 2700;
    public static final boolean POLLEN_FLYWHEEL_REVERSED = false;
    public static final double  POLLEN_FLOWER_POWER      = 1.0;
    public static final boolean POLLEN_FLOWER_REVERSED   = false;
    public static final double  POLLEN_SERVO_REST        = 0.0;
    public static final double  POLLEN_SERVO_PUSH        = 0.5;

    // ===================== TURRET (περιστρεφόμενο shooter) =====================
    // Το turret κοιτάει ΣΥΝΕΧΕΙΑ το HIVE (scorable CELL της συμμαχίας μας):
    //   - η κάμερα δίνει τη διεύθυνση του HIVE ως προς το ρομπότ,
    //   - το γυροσκόπιο (IMU) κρατάει τη διεύθυνση αυτή στον κόσμο όταν στρίβει το ρομπότ.
    //
    // ΔΥΟ ΕΠΙΛΟΓΕΣ HARDWARE (διάλεξε ΜΙΑ):
    //   A) ΜΟΤΕΡ με encoder: TURRET_USE_SERVO = false, όνομα M_TURRET = "turretMotor"
    //      -> κλειστός έλεγχος θέσης με τον encoder (P + D + feed-forward).
    //   B) SERVO θέσης:      TURRET_USE_SERVO = true,  όνομα S_TURRET = "turretServo"
    //      -> η θέση δίνεται απευθείας (pos 0..1), το servo κρατάει μόνο του τη γωνία.
    //      ΔΕΝ χρειάζεται encoder, ΑΛΛΑ έχει όρια διαδρομής (όχι 360° ελεύθερα).
    // Αν λείπει από το configuration, όλα δουλεύουν κανονικά και το turret απλώς δεν κινείται.
    public static final boolean TURRET_USE_SERVO = false;

    // ---------- A) ΜΟΤΕΡ (TURRET_USE_SERVO = false) ----------
    // +1 = θετική ισχύς γυρνάει το turret ΑΡΙΣΤΕΡΑ (CCW, όπως το heading).
    // Αν γυρνάει ανάποδα -> -1. (Αλλάζει ΚΑΙ το πρόσημο του encoder μαζί.)
    public static final int TURRET_DIRECTION = 1;

    // Πόσα ticks encoder = ΜΙΑ ΠΛΗΡΗΣ περιστροφή (360°) ΤΟΥ TURRET:
    //   (ticks/στροφή μοτέρ) × (σχέση γραναζιών/δακτυλίου).
    // goBILDA 5203: 5.2:1=142.5 | 13.7:1=384.5 | 19.2:1=537.7 | 26.9:1=751.8 | 50.9:1=1425.1
    // goBILDA 5202: 5.2:1=142.5 | 13.7:1=384.5 | 19.2:1=537.7
    // ΠΑΡΑΔΕΙΓΜΑ: 19.2:1 μοτέρ (537.7) με δακτύλιο 3:1 -> 537.7 × 3 = 1613.1
    // ΠΡΟΣΩΡΙΝΗ ΤΙΜΗ (δεν έχει μπει ακόμα turret): βάλε τη σωστή πριν δοκιμάσεις!
    public static final double TURRET_TICKS_PER_REV = 537.7;

    // Γωνία turret όταν ο encoder είναι 0. Ιδανικά το shooter κοιτάει ΜΠΡΟΣΤΑ στο INIT
    // (τότε TURRET_ZERO_OFFSET_DEG = 0). Αριστερά = +, δεξιά = -.
    public static final double TURRET_ZERO_OFFSET_DEG = 0.0;

    // true  = ελεύθερος δακτύλιος 360°: γυρνάει πάντα από τη συντομότερη πλευρά, χωρίς όρια.
    // false = μηχανικά όρια (π.χ. καλώδια): μένει μέσα σε [TURRET_MIN_DEG, TURRET_MAX_DEG].
    public static final boolean TURRET_CONTINUOUS = true;
    public static final double  TURRET_MIN_DEG = -170.0;
    public static final double  TURRET_MAX_DEG =  170.0;

    // Ελεγκτής θέσης turret (μόνο για μοτέρ): P + απόσβεση + feed-forward στροφής
    public static final double TURRET_KP        = 0.035;  // ισχύς ανά μοίρα σφάλματος
    public static final double TURRET_KD        = 0.0010; // αφαίρεση ισχύος ανά μοίρα/δευτερόλεπτο
    public static final double TURRET_MAX_POWER = 0.70;
    public static final double TURRET_MIN_POWER = 0.04;   // ξεπερνάει την τριβή ηρεμίας
    public static final double TURRET_TOL_DEG   = 1.0;    // μέσα σε αυτό = "σημαδεμένο"
    // Feed-forward: όσο στρίβει το ρομπότ (γυροσκόπιο), το turret γυρίζει ΑΜΕΣΩΣ ανάποδα
    // με ισχύ = -headingRate / TURRET_MAX_SPEED_DPS. Έτσι δεν περιμένει να μεγαλώσει το σφάλμα.
    // TURRET_MAX_SPEED_DPS = πόσες μοίρες/δευτ. γυρνάει ΤΟ TURRET με πλήρη ισχύ (1.0).
    public static final double TURRET_MAX_SPEED_DPS = 300.0;  // ΠΡΟΣΩΡΙΝΟ - ρύθμισέ το
    public static final double TURRET_TURN_FF       = 1.0;    // 0 = χωρίς feed-forward, 1 = πλήρες

    // ---------- B) SERVO ΘΕΣΗΣ (TURRET_USE_SERVO = true) ----------
    // Το servo παίρνει θέση 0..1 που αντιστοιχεί σε γωνία μέσα στο εύρος του.
    // (Δες Turret.java: pos = TURRET_SERVO_FORWARD_POS + dir * γωνία / TURRET_SERVO_RANGE_DEG)
    // Πόσες μοίρες καλύπτει το servo από τη θέση 0 έως τη θέση 1 (π.χ. REV Smart Servo 270,
    // Axon MAX 300, ή όσο δείχνει το datasheet του servo σου).
    public static final double  TURRET_SERVO_RANGE_DEG  = 270.0;
    // Θέση servo (0..1) όπου το shooter κοιτάει ΜΠΡΟΣΤΑ (μπαίνει συνήθως 0.5).
    // Αν δεν κοιτάει ακριβώς μπροστά στο 0.5, διόρθωσέ το εδώ.
    public static final double  TURRET_SERVO_FORWARD_POS = 0.5;
    // true = αντιστραμμένη φορά (θετική γωνία -> μικρότερη θέση servo). Αν γυρνάει ανάποδα -> true.
    public static final boolean TURRET_SERVO_REVERSED   = false;

    // ---------- ΚΟΙΝΑ ----------
    // Θέση κάμερας:
    // false = ΣΤΑΘΕΡΗ στο σασί (κοιτάει μπροστά μαζί με το ρομπότ)  <-- πιο συνηθισμένο
    // true  = ΠΑΝΩ στο turret (γυρίζει μαζί με το shooter)
    public static final boolean CAMERA_ON_TURRET = false;
    // Στροφή του οπτικού άξονα της κάμερας ως προς το μπροστινό του ρομπότ (+ = αριστερά, μοίρες).
    public static final double CAMERA_YAW_OFFSET_DEG = 0.0;

    // Πόσο γρήγορα δέχεται νέες μετρήσεις από την κάμερα (0..1) και
    // μέγιστη γωνιακή ταχύτητα ρομπότ (°/s) κατά την οποία επιτρέπεται ενημέρωση από κάμερα.
    public static final double TURRET_VISION_ALPHA          = 0.25;
    public static final double TURRET_UPDATE_MAX_RATE_DPS   = 45.0;
}
