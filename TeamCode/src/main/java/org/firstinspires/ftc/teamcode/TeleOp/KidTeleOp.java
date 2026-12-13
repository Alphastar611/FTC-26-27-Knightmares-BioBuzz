package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

// Kid-friendly TeleOp: strictly robot-centric half-power drive, intake, and constant 1500 ticks/s shooting.
// No turret, no flower mechanism, and no Pinpoint dependency.
//
// Gamepad 1 Controls:
//  - Left / Right Stick : Robot-centric drive (50% max power)
//  - Left Trigger       : Intake
//  - Right Trigger      : Shoot (feeds into constant 1500 ticks/s shooter)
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
        LynxModule[] hubs = hardwareMap.getAll(LynxModule.class).toArray(new LynxModule[0]);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        DcMotor fl = hardwareMap.get(DcMotor.class, "FL");
        DcMotor bl = hardwareMap.get(DcMotor.class, "BL");
        DcMotor fr = hardwareMap.get(DcMotor.class, "FR");
        DcMotor br = hardwareMap.get(DcMotor.class, "BR");
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "Intake");
        DcMotorEx transfer = hardwareMap.get(DcMotorEx.class, "Transfer");

        // Configure Drivetrain (matches RobotHardware directions)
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
        shooter.setVelocityPIDFCoefficients(RobotHardware.SHOOTER_KP, 0, 0, RobotHardware.SHOOTER_KF);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        transfer.setDirection(DcMotor.Direction.FORWARD);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transfer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        transfer.setVelocityPIDFCoefficients(30, 0, 0, 14);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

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
        if (isStopRequested()) return;

        // Constant shooter velocity while running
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
                double y = deadband(gamepad1.left_stick_y);
                double x = deadband(gamepad1.left_stick_x);
                double rx = deadband(gamepad1.right_stick_x);

                double pFl = (y - x) - rx;
                double pBl = (y + x) - rx;
                double pFr = (y + x) + rx;
                double pBr = (y - x) + rx;
                double max = Math.max(1.0, Math.max(
                        Math.max(Math.abs(pFl), Math.abs(pBl)),
                        Math.max(Math.abs(pFr), Math.abs(pBr))));

                setDriveMotor(fl, 0, (pFl / max) * DRIVE_POWER_SCALE, lastDrive);
                setDriveMotor(bl, 1, (pBl / max) * DRIVE_POWER_SCALE, lastDrive);
                setDriveMotor(fr, 2, (pFr / max) * DRIVE_POWER_SCALE, lastDrive);
                setDriveMotor(br, 3, (pBr / max) * DRIVE_POWER_SCALE, lastDrive);

                // 2. Shoot & Intake Controls
                double rt = gamepad1.right_trigger;
                double lt = gamepad1.left_trigger;
                if (!isFeeding && rt > 0.15) {
                    isFeeding = true;
                } else if (isFeeding && rt < 0.05) {
                    isFeeding = false;
                }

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

                double intakePower = isFeeding ? 1.0
                        : gamepad1.right_bumper ? -1.0
                        : (lt < STICK_DEADBAND ? 0.0 : lt);
                if (Double.isNaN(lastIntakePower) || Math.abs(intakePower - lastIntakePower) > 0.001) {
                    intake.setPower(intakePower);
                    lastIntakePower = intakePower;
                }

                // 3. Telemetry (250ms interval)
                if (telemetryTimer.milliseconds() >= 250) {
                    telemetry.addData("Mode", "Kid TeleOp (50%% Drive)");
                    telemetry.addData("Shooter Vel", "%.0f / %.0f ticks/s", shooter.getVelocity(), SHOOTER_VEL);
                    telemetry.addData("Action", isFeeding ? "SHOOTING"
                            : intakePower > 0.0 ? "INTAKING"
                            : intakePower < 0.0 ? "OUTTAKING"
                            : "IDLE");
                    telemetry.update();
                    telemetryTimer.reset();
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

    private static double deadband(double val) {
        return Math.abs(val) < STICK_DEADBAND ? 0.0 : val;
    }
}
