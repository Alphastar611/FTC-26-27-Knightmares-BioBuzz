package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotor;

public class DriveTrain {

    public static final double STICK_DEADBAND = 0.05;
    public static final double FIELD_FORWARD_OFFSET_DEG = -90.0;
    private static final double FIELD_FORWARD_OFFSET_RAD = Math.toRadians(FIELD_FORWARD_OFFSET_DEG);
    private static final double COS_FORWARD_OFFSET = Math.cos(FIELD_FORWARD_OFFSET_RAD);
    private static final double SIN_FORWARD_OFFSET = Math.sin(FIELD_FORWARD_OFFSET_RAD);

    private final RobotHardware Hardware;
    private final double[] lastDrive = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    private boolean fieldCentric = false;

    public DriveTrain(RobotHardware Hardware) {
        this.Hardware = Hardware;
    }

    public void setFieldCentric(boolean enabled) {
        fieldCentric = enabled;
    }

    public boolean isFieldCentric() {
        return fieldCentric;
    }

    public void update(double rawY, double rawX, double rawRX) {
        update(rawY, rawX, rawRX, 0.0);
    }

    public void update(double rawY, double rawX, double rawRX, Localization loc) {
        double rawDeadY = deadband(rawY);
        double rawDeadX = deadband(rawX);
        double rx = deadband(rawRX);

        double x;
        double y;
        if (fieldCentric && (rawDeadX != 0.0 || rawDeadY != 0.0)) {
            double cosA = loc.cosYaw * COS_FORWARD_OFFSET + loc.sinYaw * SIN_FORWARD_OFFSET;
            double sinA = loc.sinYaw * COS_FORWARD_OFFSET - loc.cosYaw * SIN_FORWARD_OFFSET;
            x = rawDeadX * cosA - rawDeadY * sinA;
            y = rawDeadX * sinA + rawDeadY * cosA;
        } else {
            x = rawDeadX;
            y = rawDeadY;
        }

        applyWheelPowers(y, x, rx);
    }

    public void update(double rawY, double rawX, double rawRX, double headingRadians) {
        double rawDeadY = deadband(rawY);
        double rawDeadX = deadband(rawX);
        double rx = deadband(rawRX);

        double x;
        double y;
        if (fieldCentric && (rawDeadX != 0.0 || rawDeadY != 0.0)) {
            double effectiveHeading = headingRadians - FIELD_FORWARD_OFFSET_RAD;
            double cosA = Math.cos(effectiveHeading);
            double sinA = Math.sin(effectiveHeading);
            x = rawDeadX * cosA - rawDeadY * sinA;
            y = rawDeadX * sinA + rawDeadY * cosA;
        } else {
            x = rawDeadX;
            y = rawDeadY;
        }

        applyWheelPowers(y, x, rx);
    }

    private void applyWheelPowers(double y, double x, double rx) {
        double fl = (y - x) - rx;
        double bl = (y + x) - rx;
        double fr = (y + x) + rx;
        double br = (y - x) + rx;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(bl)), Math.max(Math.abs(fr), Math.abs(br))));

        setMotor(Hardware.FL, 0, fl / max);
        setMotor(Hardware.BL, 1, bl / max);
        setMotor(Hardware.FR, 2, fr / max);
        setMotor(Hardware.BR, 3, br / max);
    }

    private void setMotor(DcMotor motor, int idx, double power) {
        if (Hardware.needsWrite(power, lastDrive[idx], 0.005, idx)) {
            motor.setPower(power);
            lastDrive[idx] = power;
        }
    }

    private double deadband(double val) {
        return Math.abs(val) < STICK_DEADBAND ? 0 : val;
    }
}