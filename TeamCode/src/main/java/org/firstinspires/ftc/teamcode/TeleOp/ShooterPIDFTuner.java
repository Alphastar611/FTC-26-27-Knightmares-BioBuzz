package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import java.util.Iterator;
import java.util.List;

// Standalone utility OpMode for live tuning of the Shooter velocity PIDF controller.
// Completely independent of MainTeleOp so you can test different kP, kF, and RPMs safely.
//
// Gamepad 1 Controls:
//  - D-Pad Up / Down   : Adjust Target Velocity (+50 / -50 coarse, +10 / -10 fine)
//  - D-Pad Right / Left: Adjust kP (+5.0 / -5.0 coarse, +0.5 / -0.5 fine)
//  - Y / A             : Adjust kF (+0.5 / -0.5 coarse, +0.1 / -0.1 fine)
//  - X                 : Toggle Coarse / Fine adjustment step sizes
//  - B                 : Toggle Shooter motor ON / OFF
//  - Right Trigger     : Feed & shoot game element (Transfer + Intake)
//  - Left Trigger      : Intake game element (with Transfer holdback)
//  - Right Bumper      : Reverse intake (outtake)
//  - Left Bumper       : Toggle Flower mechanism UP / DOWN
//  - Back              : Reset Target Velocity, kP, and kF to defaults
//  - Left / Right Stick: Optional robot-centric drive to test shots from different distances
@TeleOp(name = "Shooter PIDF Tuner", group = "Tuning")
public class ShooterPIDFTuner extends LinearOpMode {

    // Default starting values (matching RobotHardware defaults)
    private static final double DEFAULT_TARGET_VEL = 1500.0;
    private static final double DEFAULT_KP = RobotHardware.SHOOTER_KP;
    private static final double DEFAULT_KF = RobotHardware.SHOOTER_KF;

    // Step sizes for Coarse and Fine tuning modes
    private static final double VEL_STEP_COARSE = 50.0;
    private static final double VEL_STEP_FINE = 10.0;
    private static final double KP_STEP_COARSE = 5.0;
    private static final double KP_STEP_FINE = 0.5;
    private static final double KF_STEP_COARSE = 0.5;
    private static final double KF_STEP_FINE = 0.1;

    // Shot detection & recovery thresholds (ticks/sec)
    private static final double AT_SPEED_TOLERANCE = 25.0;
    private static final double SHOT_DROP_THRESHOLD = 60.0;

    // Mechanism presets
    private static final double TURRET_CENTER_POS = 0.52;
    private static final double FLOWER_UP_POS = 0.025;
    private static final double FLOWER_DOWN_POS = 0.35;
    private static final double TRANSFER_FEED_VEL = 2800.0;
    private static final double TRANSFER_HOLD_POWER = -0.15;
    private static final double STICK_DEADBAND = 0.05;

    @Override
    @SuppressWarnings("ReassignedVariable")
    public void runOpMode() {
        // Enable manual sensor bulk caching on all REV Hubs
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Map motors, servos, and battery voltage sensor
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "Intake");
        DcMotorEx transfer = hardwareMap.get(DcMotorEx.class, "Transfer");
        DcMotor fl = hardwareMap.get(DcMotor.class, "FL");
        DcMotor bl = hardwareMap.get(DcMotor.class, "BL");
        DcMotor fr = hardwareMap.get(DcMotor.class, "FR");
        DcMotor br = hardwareMap.get(DcMotor.class, "BR");
        ServoImplEx turret = hardwareMap.get(ServoImplEx.class, "Turret");
        Servo flower = hardwareMap.get(Servo.class, "Flower Mechanism");

        Iterator<VoltageSensor> voltageSensors = hardwareMap.voltageSensor.iterator();
        VoltageSensor voltageSensor = voltageSensors.hasNext() ? voltageSensors.next() : null;

        // Configure Shooter, Intake, and Transfer
        shooter.setDirection(DcMotor.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setVelocityPIDFCoefficients(DEFAULT_KP, 0.0, 0.0, DEFAULT_KF);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        transfer.setDirection(DcMotor.Direction.FORWARD);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transfer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        transfer.setVelocityPIDFCoefficients(RobotHardware.TRANSFER_KP, 0.0, 0.0, RobotHardware.TRANSFER_KF);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Configure Drivetrain (matches RobotHardware directions)
        fr.setDirection(DcMotor.Direction.REVERSE);
        br.setDirection(DcMotor.Direction.REVERSE);
        fl.setDirection(DcMotor.Direction.FORWARD);
        bl.setDirection(DcMotor.Direction.FORWARD);
        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Center Turret & raise Flower
        turret.setPwmRange(new PwmControl.PwmRange(500, 2500));
        turret.setDirection(Servo.Direction.REVERSE);
        turret.setPosition(TURRET_CENTER_POS);

        flower.setDirection(Servo.Direction.FORWARD);
        flower.setPosition(FLOWER_UP_POS);

        // Live tunable parameters
        double targetVel = DEFAULT_TARGET_VEL;
        double kP = DEFAULT_KP;
        double kF = DEFAULT_KF;
        boolean fineMode = false;
        boolean shooterOn = true;
        boolean flowerDown = false;

        // Hardware write-caching state (only send commands over the REV Hub bus when values change)
        boolean pidDirty = true;
        boolean shooterCmdDirty = true;
        boolean isFeeding = false;
        boolean transferUsingEncoder = false;
        double lastIntakePower = Double.NaN;
        double lastTransferCmd = Double.NaN;
        double lastFlowerPos = FLOWER_UP_POS;
        double[] lastDrive = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

        // Shot velocity-dip & recovery-time measurement state:
        // Once the flywheel reaches target speed, any drop >= 60 ticks/s starts a timer
        // until the flywheel recovers back within +-25 ticks/s of targetVel.
        ElapsedTime recoveryTimer = new ElapsedTime();
        ElapsedTime telemetryTimer = new ElapsedTime();
        int loopCount = 0;
        boolean wasAtSpeed = false;
        boolean measuringRecovery = false;
        double shotMinVel = 0.0;
        double lastShotDrop = 0.0;
        double lastRecoveryMs = 0.0;
        double windowMinVel = Double.POSITIVE_INFINITY;
        double windowMaxVel = Double.NEGATIVE_INFINITY;

        telemetry.setMsTransmissionInterval(100);
        telemetry.addData("Status", "Shooter PIDF Tuner Initialized");
        telemetry.addData("D-Pad Up/Down", "Target Velocity");
        telemetry.addData("D-Pad Right/Left", "kP");
        telemetry.addData("Y / A", "kF");
        telemetry.addData("X / B", "Fine Mode / Shooter ON-OFF");
        telemetry.addData("RT / LT / LB", "Shoot / Intake / Flower");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        telemetryTimer.reset();

        try {
            //noinspection WhileCanBeDoWhile
            while (opModeIsActive()) {
                loopCount++;

                for (LynxModule hub : hubs) {
                    hub.clearBulkCache();
                }

                // --- 1. GAMEPAD 1 LIVE TUNING CONTROLS ---
                if (gamepad1.xWasPressed()) {
                    fineMode = !fineMode;
                    gamepad1.rumble(80);
                }

                double velStep = fineMode ? VEL_STEP_FINE : VEL_STEP_COARSE;
                double kpStep = fineMode ? KP_STEP_FINE : KP_STEP_COARSE;
                double kfStep = fineMode ? KF_STEP_FINE : KF_STEP_COARSE;

                if (gamepad1.dpadUpWasPressed()) {
                    targetVel = Range.clip(targetVel + velStep, 0.0, 3000.0);
                    shooterCmdDirty = true;
                    wasAtSpeed = false;
                    measuringRecovery = false;
                }
                if (gamepad1.dpadDownWasPressed()) {
                    targetVel = Range.clip(targetVel - velStep, 0.0, 3000.0);
                    shooterCmdDirty = true;
                    wasAtSpeed = false;
                    measuringRecovery = false;
                }

                if (gamepad1.dpadRightWasPressed()) {
                    kP = roundToTwoDecimals(Range.clip(kP + kpStep, 0.0, 500.0));
                    pidDirty = true;
                }
                if (gamepad1.dpadLeftWasPressed()) {
                    kP = roundToTwoDecimals(Range.clip(kP - kpStep, 0.0, 500.0));
                    pidDirty = true;
                }

                if (gamepad1.yWasPressed()) {
                    kF = roundToTwoDecimals(Range.clip(kF + kfStep, 0.0, 100.0));
                    pidDirty = true;
                }
                if (gamepad1.aWasPressed()) {
                    kF = roundToTwoDecimals(Range.clip(kF - kfStep, 0.0, 100.0));
                    pidDirty = true;
                }

                if (gamepad1.bWasPressed()) {
                    shooterOn = !shooterOn;
                    shooterCmdDirty = true;
                    wasAtSpeed = false;
                    measuringRecovery = false;
                }

                if (gamepad1.leftBumperWasPressed()) {
                    flowerDown = !flowerDown;
                }

                if (gamepad1.backWasPressed()) {
                    targetVel = DEFAULT_TARGET_VEL;
                    kP = DEFAULT_KP;
                    kF = DEFAULT_KF;
                    pidDirty = true;
                    shooterCmdDirty = true;
                    wasAtSpeed = false;
                    measuringRecovery = false;
                    gamepad1.rumble(120);
                }

                // --- 2. APPLY SHOOTER PIDF & VELOCITY ONLY WHEN CHANGED ---
                if (pidDirty) {
                    shooter.setVelocityPIDFCoefficients(kP, 0.0, 0.0, kF);
                    pidDirty = false;
                    shooterCmdDirty = true;
                }

                if (shooterCmdDirty) {
                    if (shooterOn && targetVel > 0.0) {
                        shooter.setVelocity(targetVel);
                    } else {
                        shooter.setVelocity(0.0);
                    }
                    shooterCmdDirty = false;
                }

                // --- 3. MEASURE SHOOTER VELOCITY, RIPPLE, & SHOT RECOVERY TIME ---
                double actualVel = shooter.getVelocity();
                double commandedVel = shooterOn ? targetVel : 0.0;
                double error = commandedVel - actualVel;
                boolean atSpeed = shooterOn && targetVel > 0.0 && Math.abs(error) <= AT_SPEED_TOLERANCE;

                windowMinVel = Math.min(windowMinVel, actualVel);
                windowMaxVel = Math.max(windowMaxVel, actualVel);

                if (shooterOn && targetVel > 0.0) {
                    if (!measuringRecovery) {
                        if (atSpeed) {
                            wasAtSpeed = true;
                        } else if (wasAtSpeed && (targetVel - actualVel) >= SHOT_DROP_THRESHOLD) {
                            // A game element just hit the wheel — record peak drop and recovery time
                            measuringRecovery = true;
                            shotMinVel = actualVel;
                            recoveryTimer.reset();
                        }
                    } else {
                        shotMinVel = Math.min(shotMinVel, actualVel);
                        if (atSpeed) {
                            lastShotDrop = targetVel - shotMinVel;
                            lastRecoveryMs = recoveryTimer.milliseconds();
                            measuringRecovery = false;
                            wasAtSpeed = true;
                        } else if (recoveryTimer.milliseconds() > 3000.0) {
                            // Timed out (>3s): kF/kP could not reach targetVel within tolerance
                            lastShotDrop = targetVel - shotMinVel;
                            lastRecoveryMs = -1.0;
                            measuringRecovery = false;
                            wasAtSpeed = false;
                        }
                    }
                }

                // --- 4. FEEDER, INTAKE, FLOWER, & OPTIONAL DRIVE ---
                double rightTrigger = gamepad1.right_trigger;
                double leftTrigger = gamepad1.left_trigger;
                boolean canFeed = shooterOn && targetVel > 0.0;

                if (!isFeeding && rightTrigger > 0.15 && canFeed) {
                    isFeeding = true;
                } else if (isFeeding && (rightTrigger < 0.05 || !canFeed)) {
                    isFeeding = false;
                }

                if (isFeeding) {
                    if (!transferUsingEncoder) {
                        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                        transferUsingEncoder = true;
                    }
                    if (Double.isNaN(lastTransferCmd) || Math.abs(TRANSFER_FEED_VEL - lastTransferCmd) > 1.0) {
                        transfer.setVelocity(TRANSFER_FEED_VEL);
                        lastTransferCmd = TRANSFER_FEED_VEL;
                    }
                } else {
                    if (transferUsingEncoder) {
                        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                        transferUsingEncoder = false;
                    }
                    if (Double.isNaN(lastTransferCmd) || Math.abs(TRANSFER_HOLD_POWER - lastTransferCmd) > 0.001) {
                        transfer.setPower(TRANSFER_HOLD_POWER);
                        lastTransferCmd = TRANSFER_HOLD_POWER;
                    }
                }

                double intakePower;
                if (isFeeding) {
                    intakePower = 1.0;
                } else if (gamepad1.right_bumper) {
                    intakePower = -1.0;
                } else {
                    double triggerDiff = leftTrigger - rightTrigger;
                    intakePower = (Math.abs(triggerDiff) < STICK_DEADBAND) ? 0.0 : triggerDiff;
                }

                if (Double.isNaN(lastIntakePower) || Math.abs(intakePower - lastIntakePower) > 0.001) {
                    intake.setPower(intakePower);
                    lastIntakePower = intakePower;
                }

                double flowerCmd = flowerDown ? FLOWER_DOWN_POS : FLOWER_UP_POS;
                if (Math.abs(flowerCmd - lastFlowerPos) > 0.001) {
                    flower.setPosition(flowerCmd);
                    lastFlowerPos = flowerCmd;
                }

                // Optional robot-centric mecanum drive to position the robot at different test ranges
                double y = applyDeadband(gamepad1.left_stick_y);
                double x = applyDeadband(gamepad1.left_stick_x);
                double rx = applyDeadband(gamepad1.right_stick_x);

                double pFl = (y - x) - rx;
                double pBl = (y + x) - rx;
                double pFr = (y + x) + rx;
                double pBr = (y - x) + rx;

                double maxLeft = Math.max(Math.abs(pFl), Math.abs(pBl));
                double maxRight = Math.max(Math.abs(pFr), Math.abs(pBr));
                double largestPower = Math.max(1.0, Math.max(maxLeft, maxRight));

                setDriveMotor(fl, 0, pFl / largestPower, lastDrive);
                setDriveMotor(bl, 1, pBl / largestPower, lastDrive);
                setDriveMotor(fr, 2, pFr / largestPower, lastDrive);
                setDriveMotor(br, 3, pBr / largestPower, lastDrive);

                // --- 5. LIVE TUNING TELEMETRY (every 150ms) ---
                double elapsedMs = telemetryTimer.milliseconds();
                if (elapsedMs >= 150) {
                    double avgLoopMs = elapsedMs / Math.max(1, loopCount);
                    loopCount = 0;
                    telemetryTimer.reset();

                    double spread = (windowMaxVel >= windowMinVel) ? (windowMaxVel - windowMinVel) : 0.0;
                    double batteryV = (voltageSensor != null) ? voltageSensor.getVoltage() : 0.0;

                    telemetry.addData("Shooter State", "%s | %s",
                            shooterOn ? "ON" : "OFF (Press B)",
                            atSpeed ? "AT SPEED" : "SPINNING / RECOVERING");
                    telemetry.addData("Step Mode (X)", fineMode
                            ? "FINE (Vel ±10 | P ±0.5 | F ±0.1)"
                            : "COARSE (Vel ±50 | P ±5.0 | F ±0.5)");
                    telemetry.addData("Target Vel (D-Pad U/D)", "%.0f ticks/s", targetVel);
                    telemetry.addData("Actual Vel | Error", "%.0f ticks/s | %+.0f", actualVel, error);
                    telemetry.addData("Steady Spread (Ripple)", "%.0f ticks/s (Min %.0f / Max %.0f)",
                            spread, windowMinVel, windowMaxVel);
                    telemetry.addData("kP (D-Pad L/R)", "%.2f", kP);
                    telemetry.addData("kF (A / Y)", "%.2f", kF);
                    if (lastShotDrop > 0.0) {
                        if (lastRecoveryMs >= 0.0) {
                            telemetry.addData("Last Shot Dip | Recovery", "-%.0f ticks/s | %.0f ms", lastShotDrop, lastRecoveryMs);
                        } else {
                            telemetry.addData("Last Shot Dip | Recovery", "-%.0f ticks/s | TIMEOUT (>3s)", lastShotDrop);
                        }
                    } else {
                        telemetry.addData("Last Shot Dip | Recovery", "Fire a shot with RT to measure");
                    }
                    telemetry.addData("Battery | Loop", "%.2f V | %.1f ms (%.0f Hz)",
                            batteryV, avgLoopMs, 1000.0 / Math.max(0.1, avgLoopMs));
                    telemetry.addData("Values to Copy", "P = %.2f, F = %.2f, Vel = %.0f", kP, kF, targetVel);
                    telemetry.update();

                    windowMinVel = actualVel;
                    windowMaxVel = actualVel;
                }
            }
        } finally {
            shooter.setVelocity(0.0);
            shooter.setPower(0.0);
            intake.setPower(0.0);
            if (transferUsingEncoder) {
                transfer.setVelocity(0.0);
            }
            transfer.setPower(0.0);
            fl.setPower(0.0);
            bl.setPower(0.0);
            fr.setPower(0.0);
            br.setPower(0.0);
            gamepad1.stopRumble();
        }
    }

    private static void setDriveMotor(DcMotor motor, int idx, double power, double[] lastDrive) {
        if (Double.isNaN(lastDrive[idx])
                || Math.abs(power - lastDrive[idx]) > 0.005
                || (power == 0.0 && lastDrive[idx] != 0.0)) {
            motor.setPower(power);
            lastDrive[idx] = power;
        }
    }

    private static double applyDeadband(double value) {
        return (Math.abs(value) < STICK_DEADBAND) ? 0.0 : value;
    }

    private static double roundToTwoDecimals(double value) {
        return Math.round(value * 100.0) / 100.0;
    }
}
