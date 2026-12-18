package org.firstinspires.ftc.teamcode.grobo.subsystems;

import static org.firstinspires.ftc.teamcode.grobo.RobotConfig.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/*
 * BOX (boxMotor)
 *   ΘΕΣΗ 0 = τέρμα κάτω (0 cm)
 *   ΘΕΣΗ 1 = 35 cm
 *   ΘΕΣΗ 2 = 57 cm
 *
 *   goToPreset(0..2)  πάει στη θέση και την κρατά με encoder
 *   goToCm(cm)        πάει σε οποιοδήποτε ύψος
 *   raise() / lower() χειροκίνητα με BOX_POWER
 */
public class Box {

    private final DcMotor motor;
    private int     targetTicks = 0;
    private int     targetPreset = -1;
    private boolean holding = false;

    public Box(LinearOpMode opMode) {
        motor = opMode.hardwareMap.tryGet(DcMotor.class, M_BOX);
        if (motor == null) return;
        motor.setDirection(BOX_REVERSED ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        targetTicks = cmToTicks(BOX_HOME_CM);
    }

    public boolean isAvailable() { return motor != null; }

    public static int cmToTicks(double cm) {
        return (int) Math.round((cm - BOX_HOME_CM) * BOX_TICKS_PER_CM * BOX_UP_SIGN);
    }

    public static double ticksToCm(int ticks) {
        return BOX_HOME_CM + ticks * BOX_UP_SIGN / BOX_TICKS_PER_CM;
    }

    public static int presetCount() { return BOX_POS_CM.length; }

    public void goToPreset(int index) {
        if (index < 0 || index >= BOX_POS_CM.length) return;
        goToCm(BOX_POS_CM[index]);
        targetPreset = index;
    }

      public void goToCm(double cm) {
        if (motor == null) return;
        cm = Math.max(BOX_POS_CM[0], Math.min(BOX_POS_CM[BOX_POS_CM.length - 1], cm));   // όχι πέρα από τα όρια
        targetPreset = -1;
        targetTicks  = cmToTicks(cm);
        motor.setTargetPosition(targetTicks);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setPower(Math.abs(BOX_POWER));
        holding = true;
    }
    public void goTo(int ticks) {
        if (motor == null) return;
        targetPreset = -1;
        targetTicks  = ticks;
        motor.setTargetPosition(ticks);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setPower(Math.abs(BOX_POWER));
        holding = true;
    }

    public boolean isHolding() { return holding; }

    public double targetErrorCm() {
        return Math.abs(positionCm() - ticksToCm(targetTicks));
    }

    public boolean isAtTarget() {
        return motor != null && holding && targetErrorCm() <= BOX_TOL_CM;
    }

    public boolean isAtPreset(int index) {
        return motor != null
                && index >= 0 && index < BOX_POS_CM.length
                && Math.abs(positionCm() - BOX_POS_CM[index]) <= BOX_TOL_CM;
    }

    public int targetPreset() { return targetPreset; }

    public void raise() { setPower(BOX_POWER); }
    public void lower() { setPower(-BOX_POWER); }
    public void forward() { raise(); }
    public void reverse() { lower(); }
    public void stop() { setPower(0); }

    public void setPower(double power) {
        if (motor == null) return;
        holding = false;
        targetPreset = -1;
        if (motor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        motor.setPower(power);
    }

    public boolean isBusy()   { return motor != null && motor.isBusy(); }
    public int     position() { return motor == null ? 0 : motor.getCurrentPosition(); }

    public double positionCm() { return ticksToCm(position()); }

    public String status() {
        if (motor == null) return "--";
        String pos = String.format("%.1f cm", positionCm());
        if (!holding) return "χειροκίνητα  " + pos;
        String where = (targetPreset >= 0 && targetPreset < BOX_POS_NAME.length)
                ? "ΘΕΣΗ " + targetPreset + " " + BOX_POS_NAME[targetPreset] : "πάει";
        if (isAtTarget()) return where + " ΕΤΟΙΜΗ  " + pos;
        return where + "...  " + pos;
    }
}
