package org.firstinspires.ftc.teamcode.TeleOp.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.TeleOp.hardware.TeleOpHardware;

/**
 * Dual-flywheel velocity-controlled shooter subsystem (LeftShooter + RightShooter).
 * <p>
 * Optimizations:
 *  - Caches commanded velocity so Lynx velocity packets are only sent when speed or ON/OFF changes.
 *  - Commands 0.0 ticks/sec via {@link DcMotorEx#setVelocity(double)} when toggled OFF; together with
 *    {@link DcMotor.ZeroPowerBehavior#FLOAT}, this coasts the flywheels while avoiding the FTC SDK's
 *    500ms {@code lastKnownPower} cache desynchronization bug on {@code setPower(0)}.
 */
public class ShooterSubsystem {

    public static final double SHOOTER_KP = 50.0;
    public static final double SHOOTER_KF = 15.0;
    public static final int INITIAL_TARGET_VELOCITY = 1000;
    public static final int VELOCITY_INCREMENT = 50;

    private final DcMotorEx leftShooter;
    private final DcMotorEx rightShooter;

    private int targetVelocity = INITIAL_TARGET_VELOCITY;
    private boolean shooterOn = false;
    private double lastCommandedVelocity = Double.NaN;

    public ShooterSubsystem(TeleOpHardware hardware) {
        this.leftShooter = hardware.leftShooter;
        this.rightShooter = hardware.rightShooter;

        configureFlywheel(leftShooter, DcMotor.Direction.REVERSE);
        configureFlywheel(rightShooter, DcMotor.Direction.FORWARD);
    }

    private static void configureFlywheel(DcMotorEx motor, DcMotor.Direction direction) {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setDirection(direction);
        motor.setVelocityPIDFCoefficients(SHOOTER_KP, 0.0, 0.0, SHOOTER_KF);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /** Applies the current target velocity (or 0.0 to coast) only when the command changes. */
    public void update() {
        double desiredVelocity = shooterOn ? targetVelocity : 0.0;
        if (Double.isNaN(lastCommandedVelocity) || desiredVelocity != lastCommandedVelocity) {
            leftShooter.setVelocity(desiredVelocity);
            rightShooter.setVelocity(desiredVelocity);
            lastCommandedVelocity = desiredVelocity;
        }
    }

    public void toggle() {
        shooterOn = !shooterOn;
    }

    public void incrementVelocity() {
        targetVelocity += VELOCITY_INCREMENT;
    }

    public void decrementVelocity() {
        targetVelocity = Math.max(0, targetVelocity - VELOCITY_INCREMENT);
    }

    // --- Ivy Commands ---

    /** Default continuous Ivy command maintaining dual-flywheel velocity state. */
    public Command runShooterCommand() {
        return infinite(this::update)
                .requiring(this)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND)
                .setEnd(endCondition -> {
                    leftShooter.setVelocity(0.0);
                    rightShooter.setVelocity(0.0);
                    lastCommandedVelocity = 0.0;
                });
    }

    /** Instant command: toggles both shooter flywheels ON or OFF. */
    public Command toggleCommand() {
        return instant(this::toggle);
    }

    /** Instant command: increases target shooter speed by +50 ticks/sec. */
    public Command incrementVelocityCommand() {
        return instant(this::incrementVelocity);
    }

    /** Instant command: decreases target shooter speed by -50 ticks/sec (clamped at 0). */
    public Command decrementVelocityCommand() {
        return instant(this::decrementVelocity);
    }

    // --- Telemetry Accessors (served from Lynx manual bulk cache) ---

    public int getTargetVelocity() {
        return targetVelocity;
    }

    public boolean isShooterOn() {
        return shooterOn;
    }

    public double getLeftVelocity() {
        return leftShooter.getVelocity();
    }

    public double getRightVelocity() {
        return rightShooter.getVelocity();
    }
}
