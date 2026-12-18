package org.firstinspires.ftc.teamcode.TeleOp.telemetry;

import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.TeleOp.subsystems.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.TeleOp.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.TeleOp.subsystems.TurretSubsystem;

/**
 * Throttled Driver Station telemetry manager and control-loop frequency monitor.
 * <p>
 * Formats strings and queries shooter flywheel velocities only once every 200ms (matching the
 * Driver Station transmission interval) instead of on every 2-3ms control loop iteration.
 */
public class TeleOpTelemetry {

    private static final int TELEMETRY_INTERVAL_MS = 200;

    private final Telemetry telemetry;
    private final ElapsedTime updateTimer = new ElapsedTime();
    private int loopCount = 0;

    public TeleOpTelemetry(Telemetry telemetry) {
        this.telemetry = telemetry;
        this.telemetry.setMsTransmissionInterval(TELEMETRY_INTERVAL_MS);
    }

    /** Resets loop-rate measurement window right when TeleOp transitions from INIT to ACTIVE. */
    public void startMatchTimer() {
        loopCount = 0;
        updateTimer.reset();
    }

    /** Displays live Pinpoint readiness and initial field pose while waiting in INIT. */
    public void updateInit(LocalizationSubsystem localization) {
        telemetry.addLine("Ready to Start! (Back = Set Wall Pose)");
        telemetry.addData(
                "Pinpoint Status",
                localization.isHealthy() ? "READY" : localization.getDeviceStatus()
        );
        telemetry.addData(
                "Robot Pose",
                "(%.1f in, %.1f in) @ %.1f°",
                localization.getX(),
                localization.getY(),
                localization.getYawDeg()
        );
        telemetry.update();
    }

    /** Updates Driver Station telemetry at 5 Hz while keeping non-telemetry loops zero-overhead. */
    public void update(
            LocalizationSubsystem localization,
            TurretSubsystem turret,
            ShooterSubsystem shooter
    ) {
        loopCount++;
        double elapsedMs = updateTimer.milliseconds();
        if (elapsedMs < TELEMETRY_INTERVAL_MS) {
            return;
        }

        double avgLoopMs = elapsedMs / Math.max(1, loopCount);
        double loopHz = 1000.0 / Math.max(0.1, avgLoopMs);
        loopCount = 0;
        updateTimer.reset();

        telemetry.addData("Loop Speed", "%.1f ms (%.0f Hz)", avgLoopMs, loopHz);
        telemetry.addData("Robot X", "%.2f in", localization.getX());
        telemetry.addData("Robot Y", "%.2f in", localization.getY());
        telemetry.addData("Robot Yaw", "%.2f°", localization.getYawDeg());
        telemetry.addData("Robot Yaw Total", "%.2f°", localization.getTotalYawDeg());
        telemetry.addData(
                "Target Goal",
                "(%.0f, %.0f)",
                localization.getGoalX(),
                LocalizationSubsystem.GOAL_Y
        );
        telemetry.addData(
                "Turret Auto-Aim",
                "%s (Angle %.1f° | Target %d ticks)",
                turret.isTurretOn() ? "ON" : "OFF (Homed 0°)",
                turret.getCurrentAngleDeg(),
                turret.getTargetTicks()
        );
        telemetry.addData("Turret Offset (deg)", "%.1f°", turret.getTurretOffsetDeg());
        telemetry.addData("Target Velocity", "%d ticks/s", shooter.getTargetVelocity());
        telemetry.addData("Is Shooter On?", shooter.isShooterOn());
        telemetry.addData("Left Shooter Velocity", "%.0f ticks/s", shooter.getLeftVelocity());
        telemetry.addData("Right Shooter Velocity", "%.0f ticks/s", shooter.getRightVelocity());
        telemetry.addData(
                "Pinpoint",
                localization.isHealthy() ? "OK" : localization.getDeviceStatus()
        );
        telemetry.update();
    }
}
