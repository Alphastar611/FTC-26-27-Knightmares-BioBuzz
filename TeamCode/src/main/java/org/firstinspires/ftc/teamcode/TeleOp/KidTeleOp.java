package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.List;

// Kid-friendly outreach/demo TeleOp: strictly robot-centric half-power driving,
// simple intake/outtake, and constant 1500 ticks/sec shooting.
// Does not move the turret or flower servo and does not require Pinpoint odometry.
//
// Gamepad 1 Controls:
//  - Left / Right Stick : Robot-centric drive (limited to 50% max power)
//  - Left Trigger       : Intake
//  - Right Trigger      : Shoot (feeds into constant 1500 ticks/sec flywheel)
//  - Right Bumper       : Outtake (reverse intake)
@TeleOp(name = "Kid TeleOp", group = "TeleOp")
public class KidTeleOp extends LinearOpMode {

    private static final double DRIVE_POWER_SCALE = 0.50;
    private static final double STICK_DEADBAND = 0.05;
    private static final double SHOOTER_VEL = 1500.0;
    private static final double TRANSFER_FEED_VEL = 2800.0;
    private static final double TRANSFER_HOLD_POWER = -0.15;

    @Override
    @SuppressWarnings("ReassignedVariable")
    public void runOpMode() {
        // Enable manual sensor bulk caching on all REV Hubs
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Map drive and shooting motors
        DcMotor fl = hardwareMap.get(DcMotor.class, "FL");
        DcMotor bl = hardwareMap.get(DcMotor.class, "BL");
        DcMotor fr = hardwareMap.get(DcMotor.class, "FR");
        DcMotor br = hardwareMap.get(DcMotor.class, "BR");
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "Intake");
        DcMotorEx transfer = hardwareMap.get(DcMotorEx.class, "Transfer");

        // Configure drivetrain directions & coasting (matches RobotHardware)
        fr.setDirection(DcMotor.Direction.REVERSE);
        br.setDirection(DcMotor.Direction.REVERSE);
        fl.setDirection(DcMotor.Direction.FORWARD);
        bl.setDirection(DcMotor.Direction.FORWARD);
        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Configure Shooter, Intake, and Transfer (matches RobotHardware PIDF & directions)
        shooter.setDirection(DcMotor.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setVelocityPIDFCoefficients(RobotHardware.SHOOTER_KP, 0.0, 0.0, RobotHardware.SHOOTER_KF);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        transfer.setDirection(DcMotor.Direction.FORWARD);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transfer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        transfer.setVelocityPIDFCoefficients(RobotHardware.TRANSFER_KP, 0.0, 0.0, RobotHardware.TRANSFER_KF);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Track last sent commands so we only write to the REV Hub when values change
        double[] lastDrive = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        boolean isFeeding = false;
        boolean transferUsingEncoder = false;
        double lastTransferCmd = Double.NaN;
        double lastIntakePower = Double.NaN;

        telemetry.setMsTransmissionInterval(100);
        telemetry.addData("Status", "READY — Kid TeleOp");
        telemetry.addData("Drive", "Sticks (Robot-Centric, 50%% Power)");
        telemetry.addData("Intake / Outtake", "Left Trigger / Right Bumper");
        telemetry.addData("Shoot", "Right Trigger (Constant %.0f ticks/s)", SHOOTER_VEL);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        // Spin up the shooter flywheel to a constant demo speed once Play is pressed
        shooter.setVelocity(SHOOTER_VEL);

        ElapsedTime telemetryTimer = new ElapsedTime();
        telemetryTimer.reset();

        try {
            //noinspection WhileCanBeDoWhile
            while (opModeIsActive()) {
                for (LynxModule hub : hubs) {
                    hub.clearBulkCache();
                }

                // 1. Half-Power Robot-Centric Mecanum Drive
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

                setDriveMotor(fl, 0, (pFl / largestPower) * DRIVE_POWER_SCALE, lastDrive);
                setDriveMotor(bl, 1, (pBl / largestPower) * DRIVE_POWER_SCALE, lastDrive);
                setDriveMotor(fr, 2, (pFr / largestPower) * DRIVE_POWER_SCALE, lastDrive);
                setDriveMotor(br, 3, (pBr / largestPower) * DRIVE_POWER_SCALE, lastDrive);

                // 2. Shoot & Intake Controls
                double rightTrigger = gamepad1.right_trigger;
                double leftTrigger = gamepad1.left_trigger;

                // Trigger hysteresis prevents rapid mode toggling if the trigger is held lightly
                if (!isFeeding && rightTrigger > 0.15) {
                    isFeeding = true;
                } else if (isFeeding && rightTrigger < 0.05) {
                    isFeeding = false;
                }

                // Feed elements forward into the flywheel when shooting; hold back gently otherwise
                if (isFeeding) {
                    if (!transferUsingEncoder) {
                        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                        transferUsingEncoder = true;
                    }
                    if (Double.isNaN(lastTransferCmd) || Math.abs(TRANSFER_FEED_VEL - lastTransferCmd) > 5.0) {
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

                // Determine intake motor power from shooting state, outtake bumper, or intake trigger
                double intakePower;
                if (isFeeding) {
                    intakePower = 1.0;
                } else if (gamepad1.right_bumper) {
                    intakePower = -1.0;
                } else {
                    intakePower = (leftTrigger < STICK_DEADBAND) ? 0.0 : leftTrigger;
                }

                if (Double.isNaN(lastIntakePower) || Math.abs(intakePower - lastIntakePower) > 0.001) {
                    intake.setPower(intakePower);
                    lastIntakePower = intakePower;
                }

                // 3. Throttled Telemetry (every 250ms)
                if (telemetryTimer.milliseconds() >= 250) {
                    telemetry.addData("Mode", "Kid TeleOp (50%% Drive)");
                    telemetry.addData("Shooter Vel", "%.0f / %.0f ticks/s", shooter.getVelocity(), SHOOTER_VEL);
                    telemetry.addData("Action", describeAction(isFeeding, intakePower));
                    telemetry.update();
                    telemetryTimer.reset();
                }
            }
        } finally {
            // Safely stop all motors (velocity PID motors use setVelocity(0) first)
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
        }
    }

    private static String describeAction(boolean isFeeding, double intakePower) {
        if (isFeeding) {
            return "SHOOTING";
        }
        if (intakePower > 0.0) {
            return "INTAKING";
        }
        if (intakePower < 0.0) {
            return "OUTTAKING";
        }
        return "IDLE";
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
}
