package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.Auto.PoseStorage;

// Primary competition TeleOp with automatic Pinpoint pose handoff from Autonomous,
// auto-aiming turret, distance-based shooter speed, and current-based pickup feedback.
//
// Driver 1 (Gamepad 1) Controls:
//  - Left Stick          : Drive / Strafe
//  - Right Stick X       : Rotate robot
//  - Right Stick Button  : Toggle Robot-Centric / Field-Centric drive
//  - Left Trigger        : Intake game elements
//  - Right Trigger       : Shoot (feeds when shooter is ON and turret is in range)
//  - Right Bumper        : Outtake (reverse intake)
//  - Left Bumper         : Toggle Flower mechanism UP / DOWN
//  - A                   : Toggle automatic Turret aiming ON / OFF (parks at center when OFF)
//  - B                   : Toggle Shooter flywheel ON / OFF
//  - Back (Select/Share) : Reset odometry pose & gyro to default start position (must be stationary)
//
// Operator / Driver 2 (Gamepad 2) Controls:
//  - D-Pad Left / Right  : Trim turret heading (+5° / -5°)
//  - D-Pad Up / Down     : Trim shooter velocity (+20 / -20 ticks/sec)
//  - Y / A               : Trim Flower DOWN servo position (-0.01 / +0.01)
//  - B (hold)            : Signal Driver 1 (Green gamepad LED + rumble)
@TeleOp(name = "MainTeleOp")
public class MainTeleOp extends LinearOpMode {

    @Override
    @SuppressWarnings("ReassignedVariable")
    public void runOpMode() {
        // 1. Initialize hardware & load saved Autonomous pose onto Pinpoint
        RobotHardware hardware = new RobotHardware();
        hardware.init(hardwareMap, true);

        Localization localization = new Localization(hardware);
        DriveTrain drivetrain = new DriveTrain(hardware);
        Feeder feeder = new Feeder(hardware);
        TurretShooter turretShooter = new TurretShooter(hardware);

        ElapsedTime telemetryTimer = new ElapsedTime();
        ElapsedTime signalTimer = new ElapsedTime();
        boolean operatorSignaling = false;
        int loopCount = 0;

        telemetry.setMsTransmissionInterval(100);

        // 2. Pre-Start (INIT) Loop: show live pose diagnostics without moving any motors/servos.
        //    Allows Driver 1 to press Back during INIT to clear a bad Auto pose before START.
        //noinspection WhileCanBeDoWhile
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.backWasPressed()) {
                if (localization.isStationary()) {
                    localization.resetPose();
                    gamepad1.rumble(150);
                } else {
                    gamepad1.rumble(300);
                }
            }

            localization.update();

            Pose cachedAutoPose = PoseStorage.currentPose;
            boolean hasAutoPose = PoseStorage.hasAutoPose && cachedAutoPose != null;
            telemetry.addData(
                    "Handoff Status",
                    hasAutoPose ? "Auto Pose Loaded! (Back = Reset)" : "No Auto Run (Using Defaults)"
            );
            if (hasAutoPose) {
                telemetry.addData(
                        "Cached Auto Pose",
                        "(%.1f, %.1f) @ %.1f°",
                        cachedAutoPose.x(),
                        cachedAutoPose.y(),
                        Math.toDegrees(cachedAutoPose.heading())
                );
            }
            telemetry.addData(
                    "Current Pinpoint Pose",
                    "(%.1f, %.1f) @ %.1f°",
                    localization.x,
                    localization.y,
                    localization.yaw
            );
            telemetry.addData("Pinpoint Status", localization.status);
            telemetry.update();
            sleep(50);
        }

        if (isStopRequested()) {
            return;
        }

        // Set Driver 1's default PS5 LED color to steady Blue on match start
        gamepad1.setLedColor(0.0, 0.0, 1.0, Gamepad.LED_DURATION_CONTINUOUS);
        telemetryTimer.reset();

        // 3. Main TeleOp Control Loop
        try {
            //noinspection WhileCanBeDoWhile
            while (opModeIsActive()) {
                loopCount++;
                hardware.beginLoop();

                // --- Driver 1 Button Controls ---
                if (gamepad1.backWasPressed()) {
                    if (localization.isStationary()) {
                        localization.resetPose();
                    } else {
                        gamepad1.rumble(150);
                    }
                }
                if (gamepad1.aWasPressed()) {
                    turretShooter.toggleTurret();
                }
                if (gamepad1.bWasPressed()) {
                    turretShooter.toggleShooter();
                }
                if (gamepad1.leftBumperWasPressed()) {
                    feeder.toggleFlower();
                }
                if (gamepad1.rightStickButtonWasPressed()) {
                    drivetrain.setFieldCentric(!drivetrain.isFieldCentric());
                    gamepad1.rumble(100);
                }

                // --- Operator (Gamepad 2) Live Trims ---
                if (gamepad2.dpadRightWasPressed()) {
                    turretShooter.adjustHeading(-5);
                }
                if (gamepad2.dpadLeftWasPressed()) {
                    turretShooter.adjustHeading(5);
                }
                if (gamepad2.dpadDownWasPressed()) {
                    turretShooter.adjustVelocity(-20);
                }
                if (gamepad2.dpadUpWasPressed()) {
                    turretShooter.adjustVelocity(20);
                }
                if (gamepad2.yWasPressed()) {
                    feeder.adjustFlowerDownPos(-0.01);
                }
                if (gamepad2.aWasPressed()) {
                    feeder.adjustFlowerDownPos(0.01);
                }

                // --- Operator B-Button Driver Signal (Green LED + Rumble on Driver 1) ---
                if (gamepad2.b) {
                    if (!operatorSignaling || signalTimer.milliseconds() >= 450) {
                        gamepad1.setLedColor(0.0, 1.0, 0.0, 2000);
                        gamepad1.rumble(0.7, 0.7, 500);
                        signalTimer.reset();
                        operatorSignaling = true;
                    }
                } else if (operatorSignaling) {
                    gamepad1.stopRumble();
                    gamepad1.setLedColor(0.0, 0.0, 1.0, Gamepad.LED_DURATION_CONTINUOUS);
                    operatorSignaling = false;
                }

                // --- Subsystem Updates ---
                // Order matters: Localization -> DriveTrain & TurretShooter -> Feeder
                // so Feeder always checks up-to-date turret range on this loop.
                localization.update();

                drivetrain.update(
                        gamepad1.left_stick_y,
                        gamepad1.left_stick_x,
                        gamepad1.right_stick_x,
                        localization
                );

                boolean hitTurretTravelLimit = turretShooter.update(localization);
                if (hitTurretTravelLimit) {
                    gamepad1.rumble(150);
                }

                feeder.update(
                        gamepad1.right_trigger,
                        gamepad1.left_trigger,
                        gamepad1.right_bumper,
                        turretShooter.isReadyToFeed(),
                        gamepad1,
                        !operatorSignaling
                );

                // --- Throttled Driver Station Telemetry (every 250ms) ---
                double elapsedMs = telemetryTimer.milliseconds();
                if (elapsedMs >= 250) {
                    double avgLoopMs = elapsedMs / Math.max(1, loopCount);
                    loopCount = 0;
                    telemetryTimer.reset();

                    telemetry.addData("Loop Time", "%.1f ms (%.0f Hz)", avgLoopMs, 1000.0 / Math.max(0.1, avgLoopMs));
                    telemetry.addData("Drive Mode", drivetrain.isFieldCentric() ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
                    telemetry.addData("Pose (X, Y, Yaw)", "%.1f, %.1f, %.1f°", localization.x, localization.y, localization.yaw);
                    telemetry.addData("Goal (X, Y) | Dist", "%.1f, %.1f | %.1f in",
                            turretShooter.goalX, turretShooter.goalY, turretShooter.distance);
                    telemetry.addData("Shooter Vel (Act / Cmd)", "%.0f / %.0f",
                            turretShooter.getActualVelocity(), turretShooter.getCommandedVelocity());
                    telemetry.addData("Turret In Range", turretShooter.turretInRange);
                    telemetry.addData("Trims (Vel / Head)", "%d / %d",
                            turretShooter.velocityOffset, turretShooter.headingOffset);
                    telemetry.addData("Flower Down Pos", "%.3f (%s)",
                            feeder.getFlowerDownPos(), feeder.flowerOn ? "DOWN" : "UP");
                    telemetry.addData("Pinpoint", localization.pinpointOK ? "OK" : localization.status);
                    telemetry.update();
                }
            }
        } finally {
            // 4. Safe Shutdown: clear stale Auto pose and halt every motor on stop/abort
            PoseStorage.reset();
            hardware.stopAll();
            gamepad1.stopRumble();
        }
    }
}
