package org.firstinspires.ftc.teamcode.TeleOp.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.TeleOp.hardware.TeleOpHardware;

/**
 * Continuous 360-degree motor-driven turret subsystem with shortest-path tracking,
 * nearest-zero homing, live operator heading trim, and Lynx write-caching.
 * <p>
 * Optimizations:
 *  - Reads {@code turret.getCurrentPosition()} once per loop from the Lynx manual bulk cache
 *    (replacing 4 separate uncached USB reads per loop in the monolithic TeleOp).
 *  - Caches {@code lastCommandedTargetTicks} so {@code setTargetPosition()} is only sent over
 *    the Lynx bus when the target tick count actually changes.
 *  - Latches {@code homeTargetTicks} to the nearest 0-degree multiple when auto-aim turns OFF,
 *    preventing +/-180-degree boundary oscillation and eliminating idle bus traffic.
 */
public class TurretSubsystem {

    public static final int TICKS_PER_REVOLUTION = 1600;
    public static final double TICKS_PER_DEGREE = TICKS_PER_REVOLUTION / 360.0;
    public static final double POSITION_KP = 10.0;
    public static final double MAX_TURRET_VELOCITY = 1500.0;
    public static final double TRIM_STEP_DEG = 5.0;

    private final DcMotorEx turret;

    private boolean turretOn = false;
    private double turretOffsetDeg = 0.0;

    private double currentAngleDeg = 0.0;
    private int homeTargetTicks = 0;
    private int lastCommandedTargetTicks = 0;

    public TurretSubsystem(TeleOpHardware hardware) {
        this.turret = hardware.turret;

        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPositionPIDFCoefficients(POSITION_KP);
        turret.setVelocity(MAX_TURRET_VELOCITY);
    }

    /**
     * Updates turret target position using shortest-path continuous rotation toward the active
     * goal when ON, or holds the nearest 0-degree revolution mark when OFF.
     */
    public void update(LocalizationSubsystem localization) {
        // Single encoder read per loop (served from TeleOpHardware's Lynx manual bulk cache)
        int currentTicks = turret.getCurrentPosition();
        currentAngleDeg = currentTicks / TICKS_PER_DEGREE;

        int desiredTargetTicks;
        if (turretOn && localization.isHealthy()) {
            double desiredTurretDeg = AngleUnit.normalizeDegrees(
                    localization.getAngleToGoalDeg() - localization.getYawDeg() + turretOffsetDeg
            );
            double errorDeg = AngleUnit.normalizeDegrees(desiredTurretDeg - currentAngleDeg);
            desiredTargetTicks = (int) Math.round(currentTicks + (errorDeg * TICKS_PER_DEGREE));
        } else {
            desiredTargetTicks = homeTargetTicks;
        }

        if (desiredTargetTicks != lastCommandedTargetTicks) {
            turret.setTargetPosition(desiredTargetTicks);
            lastCommandedTargetTicks = desiredTargetTicks;
        }
    }

    /** Toggles auto-aim ON/OFF, latching the nearest 0-degree mark without unwinding when turned OFF. */
    public void toggleAutoAim() {
        turretOn = !turretOn;
        if (!turretOn) {
            latchNearestZeroTarget();
        }
    }

    public void adjustOffsetDeg(double deltaDeg) {
        turretOffsetDeg += deltaDeg;
    }

    private void latchNearestZeroTarget() {
        int ticks = turret.getCurrentPosition();
        double deg = ticks / TICKS_PER_DEGREE;
        double homeErrorDeg = AngleUnit.normalizeDegrees(-deg);
        homeTargetTicks = (int) Math.round(ticks + (homeErrorDeg * TICKS_PER_DEGREE));
    }

    // --- Ivy Commands ---

    /** Default continuous Ivy command running shortest-path turret tracking or nearest-zero hold. */
    public Command aimTurretCommand(LocalizationSubsystem localization) {
        return infinite(() -> update(localization))
                .requiring(this)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND);
    }

    /** Instant command: toggles turret auto-aim ON or OFF (snaps to nearest 0° when OFF). */
    public Command toggleAutoAimCommand() {
        return instant(this::toggleAutoAim);
    }

    /** Instant command: trims turret aim +5° counter-clockwise (Gamepad 2 D-Pad Left). */
    public Command trimCounterClockwiseCommand() {
        return instant(() -> adjustOffsetDeg(TRIM_STEP_DEG));
    }

    /** Instant command: trims turret aim -5° clockwise (Gamepad 2 D-Pad Right). */
    public Command trimClockwiseCommand() {
        return instant(() -> adjustOffsetDeg(-TRIM_STEP_DEG));
    }

    // --- Telemetry Accessors ---

    public boolean isTurretOn() {
        return turretOn;
    }

    public double getTurretOffsetDeg() {
        return turretOffsetDeg;
    }

    public double getCurrentAngleDeg() {
        return currentAngleDeg;
    }

    public int getTargetTicks() {
        return lastCommandedTargetTicks;
    }
}
