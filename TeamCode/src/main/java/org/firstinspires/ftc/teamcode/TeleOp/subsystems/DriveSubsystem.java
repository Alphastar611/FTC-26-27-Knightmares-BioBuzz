package org.firstinspires.ftc.teamcode.TeleOp.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.qualcomm.robotcore.hardware.DcMotor;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.teamcode.TeleOp.hardware.TeleOpHardware;

/**
 * Mecanum drivetrain subsystem with joystick deadband filtering and Lynx write-caching.
 */
public class DriveSubsystem {

    private static final double STICK_DEADBAND = 0.05;
    private static final double POWER_WRITE_TOLERANCE = 0.005;

    private final DcMotor frontLeft;
    private final DcMotor backLeft;
    private final DcMotor frontRight;
    private final DcMotor backRight;

    private final double[] lastPowers = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    public DriveSubsystem(TeleOpHardware hardware) {
        this.frontLeft = hardware.frontLeft;
        this.backLeft = hardware.backLeft;
        this.frontRight = hardware.frontRight;
        this.backRight = hardware.backRight;

        frontLeft.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.FORWARD);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * Mixes forward, strafe, and rotation inputs into normalized mecanum wheel powers
     * and only writes to the REV Lynx Hub when a wheel's power actually changes.
     */
    public void drive(double rawForward, double rawStrafe, double rawTurn) {
        double y = applyDeadband(rawForward);
        double x = applyDeadband(rawStrafe);
        double rx = applyDeadband(rawTurn);

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        setWheelPower(frontLeft, 0, (y - x - rx) / denominator);
        setWheelPower(backLeft, 1, (y + x - rx) / denominator);
        setWheelPower(frontRight, 2, (y + x + rx) / denominator);
        setWheelPower(backRight, 3, (y - x + rx) / denominator);
    }

    /** Halts all four drive wheels immediately. */
    public void stop() {
        setWheelPower(frontLeft, 0, 0.0);
        setWheelPower(backLeft, 1, 0.0);
        setWheelPower(frontRight, 2, 0.0);
        setWheelPower(backRight, 3, 0.0);
    }

    /**
     * Default continuous Ivy command for TeleOp driving.
     * Suspends cleanly if an automated drive command ever takes temporary control.
     */
    public Command teleOpDriveCommand(
            DoubleSupplier forwardSupplier,
            DoubleSupplier strafeSupplier,
            DoubleSupplier turnSupplier
    ) {
        return infinite(() -> drive(
                forwardSupplier.getAsDouble(),
                strafeSupplier.getAsDouble(),
                turnSupplier.getAsDouble()
        ))
                .requiring(this)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND)
                .setEnd(endCondition -> stop());
    }

    private void setWheelPower(DcMotor motor, int index, double power) {
        if (TeleOpHardware.hasPowerChanged(power, lastPowers[index], POWER_WRITE_TOLERANCE)) {
            motor.setPower(power);
            lastPowers[index] = power;
        }
    }

    private static double applyDeadband(double value) {
        return (Math.abs(value) < STICK_DEADBAND) ? 0.0 : value;
    }
}
