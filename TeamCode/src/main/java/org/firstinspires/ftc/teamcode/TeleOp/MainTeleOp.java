package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.Auto.PoseStorage;

@TeleOp(name = "MainTeleOp")
public class MainTeleOp extends LinearOpMode {

    @Override
    @SuppressWarnings("ReassignedVariable")
    public void runOpMode() {
        RobotHardware Hardware = new RobotHardware();

        // Initialize hardware with auto pose handoff enabled
        Hardware.init(hardwareMap, true);

        Localization localization = new Localization(Hardware);

        DriveTrain drivetrain = new DriveTrain(Hardware);
        Feeder feeder = new Feeder(Hardware);
        TurretShooter turretShooter = new TurretShooter(Hardware);

        ElapsedTime telemetryTimer = new ElapsedTime();
        ElapsedTime signalTimer = new ElapsedTime();
        boolean operatorSignaling = false;
        int loopCount = 0;

        telemetry.setMsTransmissionInterval(100);

        // --- DEBUG INITIALIZATION LOOP ---
        //noinspection WhileCanBeDoWhile
        while (!isStarted() && !isStopRequested()) {
            localization.update();
            Pose cachedAutoPose = PoseStorage.currentPose;
            boolean hasAutoPose = PoseStorage.hasAutoPose && cachedAutoPose != null;
            telemetry.addData("Handoff Status", hasAutoPose ? "Auto Pose Loaded!" : "No Auto Run (Using Defaults)");
            if (hasAutoPose) {
                telemetry.addData("Cached Auto Pose", "(%.1f, %.1f) @ %.1f°",
                        cachedAutoPose.x(),
                        cachedAutoPose.y(),
                        Math.toDegrees(cachedAutoPose.heading()));
            }
            telemetry.addData("Current Pinpoint Pose", "(%.1f, %.1f) @ %.1f°", localization.x, localization.y, localization.yaw);
            telemetry.addData("Pinpoint Status", localization.status);
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) return;

        gamepad1.setLedColor(0.0, 0.0, 1.0, Gamepad.LED_DURATION_CONTINUOUS);
        telemetryTimer.reset();

        try {
            //noinspection WhileCanBeDoWhile
            while (opModeIsActive()) {
                loopCount++;
                Hardware.beginLoop();

                // Driver 1 Controls
                if (gamepad1.backWasPressed()) {
                    if (localization.isStationary()) localization.resetPose();
                    else gamepad1.rumble(150);
                }
                if (gamepad1.aWasPressed()) turretShooter.toggleTurret();
                if (gamepad1.bWasPressed()) turretShooter.toggleShooter();
                if (gamepad1.leftBumperWasPressed()) feeder.toggleFlower();
                if (gamepad1.rightStickButtonWasPressed()) {
                    drivetrain.setFieldCentric(!drivetrain.isFieldCentric());
                    gamepad1.rumble(100);
                }

                // Driver 2 Live Trims
                if (gamepad2.dpadRightWasPressed()) turretShooter.adjustHeading(-5);
                if (gamepad2.dpadLeftWasPressed()) turretShooter.adjustHeading(5);
                if (gamepad2.dpadDownWasPressed()) turretShooter.adjustVelocity(-20);
                if (gamepad2.dpadUpWasPressed()) turretShooter.adjustVelocity(20);

                // Flower Down Position Live Trim (Gamepad 2 Y / A)
                if (gamepad2.yWasPressed()) feeder.adjustFlowerDownPos(-0.01);
                if (gamepad2.aWasPressed()) feeder.adjustFlowerDownPos(+0.01);

                // Operator B Button Signal (Rumble & Green LED on Driver 1's Gamepad)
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

                // Update Subsystems (TurretShooter before Feeder so turretInRange reflects current pose)
                localization.update();
                drivetrain.update(
                        gamepad1.left_stick_y,
                        gamepad1.left_stick_x,
                        gamepad1.right_stick_x,
                        localization
                );

                if (turretShooter.update(localization)) {
                    gamepad1.rumble(150);
                }

                // Feeder update (blocks feeding if turret is out of range or shooter is toggled OFF)
                feeder.update(
                        gamepad1.right_trigger,
                        gamepad1.left_trigger,
                        gamepad1.right_bumper,
                        turretShooter.isReadyToFeed(),
                        gamepad1,
                        !operatorSignaling
                );

                // Telemetry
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
            PoseStorage.reset();
            Hardware.stopAll();
            gamepad1.stopRumble();
        }
    }
}