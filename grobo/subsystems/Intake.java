package org.firstinspires.ftc.teamcode.grobo.subsystems;

import static org.firstinspires.ftc.teamcode.grobo.RobotConfig.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/*
 * INTAKE (mI) + servo
 *   in()          μαζεύει (μόνο το μοτέρ)
 *   out()         βγάζει (μόνο το μοτέρ)
 *   stop()        σταματά το μοτέρ
 *   currentRpm()  τρέχον RPM του ΜΟΤΕΡ (χωρίς gearbox)
 *   servoActive() / servoRest() / setServoDeg(μοίρες) / setServo(θέση)
 *                 ξεχωριστός έλεγχος του servo (το μοτέρ ΔΕΝ το κουνάει πια)
 *
 * Το servo ορίζεται σε ΜΟΙΡΕΣ (RobotConfig: INTAKE_SERVO_RANGE_DEG,
 * INTAKE_SERVO_ACTIVE_DEG, INTAKE_SERVO_REST_DEG) και μετατρέπεται σε 0..1.
 */
public class Intake {

    private final DcMotorEx motor;
    private final Servo     servo;

    // ticks ανά στροφή του ΜΟΤΕΡ (χωρίς gearbox): 28 για goBILDA 5203/5202 και REV HD Hex
    private static final double INTAKE_TICKS_PER_REV = 28;

    public Intake(LinearOpMode opMode) {
        motor = opMode.hardwareMap.tryGet(DcMotorEx.class, M_INTAKE);
        if (motor != null) {
            motor.setDirection(INTAKE_REVERSED ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        servo = opMode.hardwareMap.tryGet(Servo.class, S_INTAKE);
        if (servo != null) {
            servo.setDirection(INTAKE_SERVO_REVERSED ? Servo.Direction.REVERSE
                    : Servo.Direction.FORWARD);
            servoRest();
        }
    }

    public boolean isAvailable() { return motor != null; }
    public boolean hasServo()    { return servo != null; }

    // ---------------------------------------------------------------- μοτέρ

    public void in()   { setPower(INTAKE_POWER); }
    public void out()  { setPower(-INTAKE_REVERSE_POWER); }
    public void stop() { setPower(0); }

    public void setPower(double power) {
        if (motor != null) motor.setPower(power);
    }

    /** Τρέχον RPM του μοτέρ χωρίς gearbox (αρνητικό όταν γυρίζει ΕΞΩ). */
    public double currentRpm() {
        if (motor == null) return 0;
        return motor.getVelocity() * 60.0 / INTAKE_TICKS_PER_REV;   // ticks/sec -> RPM
    }

    // ---------------------------------------------------------------- servo

    /** Μετατροπή μοιρών σε θέση servo 0..1. */
    private static double degToPos(double deg) {
        return Range.clip(deg / INTAKE_SERVO_RANGE_DEG, 0.0, 1.0);
    }

    public void servoActive() { setServoDeg(INTAKE_SERVO_ACTIVE_DEG); }
    public void servoRest()   { setServoDeg(INTAKE_SERVO_REST_DEG); }

    /** Μετακινεί το servo σε γωνία (μοίρες). */
    public void setServoDeg(double degrees) {
        if (servo != null) servo.setPosition(degToPos(degrees));
    }

    /** Για δοκιμές: μετακινεί το servo σε θέση 0..1. */
    public void setServo(double position) {
        if (servo != null) servo.setPosition(Range.clip(position, 0.0, 1.0));
    }
}
