package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * Mecanum drivetrain controller supporting both Robot-Centric and Field-Centric driving.
 * <p>
 * In Robot-Centric mode (default), pushing the stick forward drives in the direction the
 * robot is currently facing. In Field-Centric mode, pushing the stick forward always drives
 * downfield away from the driver wall regardless of robot rotation.
 */
public class DriveTrain {

    // Ignore tiny thumbstick drift near the center position
    public static final double STICK_DEADBAND = 0.05;

    // At the default start heading (-90°), the robot faces downfield away from the driver
    public static final double FIELD_FORWARD_OFFSET_DEG = -90.0;
    private static final double FIELD_FORWARD_OFFSET_RAD = Math.toRadians(FIELD_FORWARD_OFFSET_DEG);

    private final RobotHardware hardware;
    private final double[] lastWheelPowers = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    private boolean fieldCentric = false;

    public DriveTrain(RobotHardware hardware) {
        this.hardware = hardware;
    }

    public void setFieldCentric(boolean enabled) {
        fieldCentric = enabled;
    }

    public boolean isFieldCentric() {
        return fieldCentric;
    }

    /** Updates drivetrain in robot-centric mode (heading = 0). */
    public void update(double rawY, double rawX, double rawRX) {
        update(rawY, rawX, rawRX, 0.0);
    }

    /** Updates drivetrain using the current heading from Localization. */
    public void update(double rawY, double rawX, double rawRX, Localization loc) {
        update(rawY, rawX, rawRX, Math.toRadians(loc.yaw));
    }

    /**
     * Computes and applies mecanum wheel powers from gamepad stick inputs.
     *
     * @param rawY           Left stick Y (note: FTC gamepads report negative values when pushed up)
     * @param rawX           Left stick X (strafe left/right)
     * @param rawRX          Right stick X (rotate counter-clockwise/clockwise)
     * @param headingRadians Current robot field heading in radians
     */
    public void update(double rawY, double rawX, double rawRX, double headingRadians) {
        double stickY = applyDeadband(rawY);
        double stickX = applyDeadband(rawX);
        double turn = applyDeadband(rawRX);

        double driveX;
        double driveY;
        if (fieldCentric && (stickX != 0.0 || stickY != 0.0)) {
            // Rotate the joystick vector by the robot's heading relative to downfield
            double relativeHeading = headingRadians - FIELD_FORWARD_OFFSET_RAD;
            double cos = Math.cos(relativeHeading);
            double sin = Math.sin(relativeHeading);

            driveX = stickX * cos - stickY * sin;
            driveY = stickX * sin + stickY * cos;
        } else {
            driveX = stickX;
            driveY = stickY;
        }

        applyWheelPowers(driveY, driveX, turn);
    }

    /** Mixes forward/strafe/turn commands into four mecanum wheel powers and normalizes to [-1, 1]. */
    private void applyWheelPowers(double y, double x, double rx) {
        // Standard mecanum wheel mixing (given negative-forward stick Y and RobotHardware directions)
        double fl = (y - x) - rx;
        double bl = (y + x) - rx;
        double fr = (y + x) + rx;
        double br = (y - x) + rx;

        // If any wheel exceeds 1.0, scale all four wheels proportionally to preserve drive angle
        double maxLeft = Math.max(Math.abs(fl), Math.abs(bl));
        double maxRight = Math.max(Math.abs(fr), Math.abs(br));
        double largestPower = Math.max(1.0, Math.max(maxLeft, maxRight));

        setWheelPower(hardware.FL, 0, fl / largestPower);
        setWheelPower(hardware.BL, 1, bl / largestPower);
        setWheelPower(hardware.FR, 2, fr / largestPower);
        setWheelPower(hardware.BR, 3, br / largestPower);
    }

    private void setWheelPower(DcMotor motor, int wheelIndex, double power) {
        if (hardware.hasChanged(power, lastWheelPowers[wheelIndex], 0.005)) {
            motor.setPower(power);
            lastWheelPowers[wheelIndex] = power;
        }
    }

    private static double applyDeadband(double value) {
        return (Math.abs(value) < STICK_DEADBAND) ? 0.0 : value;
    }
}
