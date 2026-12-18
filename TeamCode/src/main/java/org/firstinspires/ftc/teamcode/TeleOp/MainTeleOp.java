package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.TeleOp.commands.CommandBindings;
import org.firstinspires.ftc.teamcode.TeleOp.hardware.TeleOpHardware;
import org.firstinspires.ftc.teamcode.TeleOp.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.TeleOp.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.TeleOp.subsystems.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.TeleOp.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.TeleOp.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.TeleOp.telemetry.TeleOpTelemetry;

/**
 * Command-Based TeleOp built on PedroPathing Ivy's {@link Scheduler} with REV Lynx manual bulk reads.
 * <p>
 * Driver 1 (Gamepad 1) Controls:
 *  - Left Stick Y / X   : Forward & Strafe Mercan Drive
 *  - Right Stick X      : Rotate Robot
 *  - Left / Right Trig  : Intake / Reverse Intake
 *  - B                  : Toggle Dual Shooter Flywheels ON / OFF
 *  - D-Pad Up / Down    : Adjust Shooter Target Velocity (+50 / -50 ticks/sec)
 *  - A                  : Toggle Continuous Turret Auto-Aim ON / OFF (snaps to nearest 0° when OFF)
 *  - Back               : Reset Pinpoint Field Pose to (-11.0", 64.5") @ -90°
 * <p>
 * Operator / Driver 2 (Gamepad 2) Controls:
 *  - D-Pad Left / Right : Manual Turret Heading Trim (+5° CCW / -5° CW)
 */
@TeleOp(name = "MainTeleOp")
public class MainTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() {
        Scheduler.reset();

        // 1. Initialize Lynx-optimized hardware & independent subsystems
        TeleOpHardware hardware = new TeleOpHardware(hardwareMap);
        LocalizationSubsystem localization = new LocalizationSubsystem(hardware);
        DriveSubsystem drive = new DriveSubsystem(hardware);
        IntakeSubsystem intake = new IntakeSubsystem(hardware);
        ShooterSubsystem shooter = new ShooterSubsystem(hardware);
        TurretSubsystem turret = new TurretSubsystem(hardware);
        TeleOpTelemetry teleOpTelemetry = new TeleOpTelemetry(telemetry);

        // 2. Bind gamepad buttons to instant subsystem commands
        CommandBindings bindings = new CommandBindings();
        bindings.onPress(() -> gamepad1.back, localization.resetPoseCommand());
        bindings.onPress(() -> gamepad1.b, shooter.toggleCommand());
        bindings.onPress(() -> gamepad1.dpad_up, shooter.incrementVelocityCommand());
        bindings.onPress(() -> gamepad1.dpad_down, shooter.decrementVelocityCommand());
        bindings.onPress(() -> gamepad1.a, turret.toggleAutoAimCommand());
        bindings.onPress(() -> gamepad2.dpad_left, turret.trimCounterClockwiseCommand());
        bindings.onPress(() -> gamepad2.dpad_right, turret.trimClockwiseCommand());

        // 3. Pre-start INIT loop: keep Pinpoint fresh & display live readiness (no motor motion)
        //noinspection WhileCanBeDoWhile
        while (!isStarted() && !isStopRequested()) {
            hardware.clearBulkCaches();
            if (gamepad1.backWasPressed()) {
                localization.resetFieldPose();
            }
            localization.update();
            teleOpTelemetry.updateInit(localization);
            sleep(50);
        }

        if (isStopRequested()) {
            Scheduler.reset();
            return;
        }

        // 4. Schedule default continuous subsystem commands onto the Ivy Scheduler
        bindings.resetState();
        Scheduler.schedule(
                drive.teleOpDriveCommand(
                        () -> -gamepad1.left_stick_y,
                        () -> gamepad1.left_stick_x,
                        () -> gamepad1.right_stick_x
                ),
                intake.teleOpIntakeCommand(
                        () -> gamepad1.left_trigger,
                        () -> gamepad1.right_trigger
                ),
                shooter.runShooterCommand(),
                turret.aimTurretCommand(localization)
        );
        teleOpTelemetry.startMatchTimer();

        // 5. High-frequency Lynx bulk-cached command loop with guaranteed fail-safe shutdown
        try {
            //noinspection WhileCanBeDoWhile
            while (opModeIsActive()) {
                hardware.clearBulkCaches();
                localization.update();
                bindings.poll();
                Scheduler.execute();
                teleOpTelemetry.update(localization, turret, shooter);
            }
        } finally {
            Scheduler.reset();
            hardware.stopAll();
        }
    }
}
