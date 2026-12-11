package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

/**
 * Shared autonomous hardware initialization, REV Hub manual bulk caching,
 * shooter/feeder command builders, Limelight AprilTag detection, and pose handoff.
 */
public class AutoMechanisms {

    public final DcMotorEx shooter;
    public final DcMotorEx intake;
    public final DcMotorEx transfer;
    public final Servo flowerMechanism;
    public final ServoImplEx turret;
    public final Limelight3A limelight;
    private final List<LynxModule> hubs;

    public int shooterVelocity;
    public int intakeVelocity;
    public int transferVelocity;
    public double flowerUpPos;
    public double flowerDownPos;

    private final ElapsedTime shooterSpinTimer = new ElapsedTime();
    private boolean transferUsingEncoder = true;
    private boolean pipelineConfigured = false;

    public AutoMechanisms(
            HardwareMap hardwareMap,
            double shooterP,
            double shooterF,
            int shooterVelocity,
            int intakeVelocity,
            int transferVelocity,
            double flowerUpPos,
            double flowerDownPos,
            double initialFlowerPos,
            double initialTurretPos,
            boolean useLimelight
    ) {
        this.shooterVelocity = shooterVelocity;
        this.intakeVelocity = intakeVelocity;
        this.transferVelocity = transferVelocity;
        this.flowerUpPos = flowerUpPos;
        this.flowerDownPos = flowerDownPos;

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        intake = hardwareMap.get(DcMotorEx.class, "Intake");
        transfer = hardwareMap.get(DcMotorEx.class, "Transfer");
        flowerMechanism = hardwareMap.get(Servo.class, "Flower Mechanism");
        turret = hardwareMap.get(ServoImplEx.class, "Turret");

        setupVelocityMotor(shooter, DcMotor.Direction.REVERSE, shooterP, shooterF);
        setupVelocityMotor(intake, DcMotor.Direction.REVERSE, 30, 16);
        setupVelocityMotor(transfer, DcMotor.Direction.FORWARD, 30, 14);

        // Match TeleOp RobotHardware turret PWM range and direction
        turret.setPwmRange(new PwmControl.PwmRange(500, 2500));
        turret.setDirection(Servo.Direction.REVERSE);
        turret.setPosition(initialTurretPos);

        flowerMechanism.setDirection(Servo.Direction.FORWARD);
        flowerMechanism.setPosition(initialFlowerPos);

        if (useLimelight) {
            limelight = hardwareMap.get(Limelight3A.class, "Ethernet Device");
            limelight.setPollRateHz(50);
            limelight.start();
            ensureLimelightPipeline();
        } else {
            limelight = null;
        }
    }

    private void setupVelocityMotor(DcMotorEx motor, DcMotor.Direction direction, double p, double f) {
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setVelocityPIDFCoefficients(p, 0, 0, f);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /** Clears REV Hub manual bulk caches once per loop for fresh, low-latency sensor reads. */
    public void clearBulkCache() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    /** Switches Limelight to pipeline 0 once connected, without blocking init if still booting. */
    public void ensureLimelightPipeline() {
        if (limelight != null && !pipelineConfigured && limelight.isConnected()) {
            pipelineConfigured = limelight.pipelineSwitch(0);
        }
    }

    public boolean isLimelightConnected() {
        return limelight != null && limelight.isConnected();
    }

    /** Displays live sensor & pose diagnostics during Init while keeping Follower timing fresh. */
    public void waitForStartReady(LinearOpMode opMode, Follower follower) {
        //noinspection WhileCanBeDoWhile
        while (!opMode.isStarted() && !opMode.isStopRequested()) {
            clearBulkCache();
            follower.update();
            Pose current = follower.pose();
            cachePose(current);
            ensureLimelightPipeline();

            opMode.telemetry.addData("Status", "READY FOR START");
            if (current != null) {
                opMode.telemetry.addData("Start Pose", "(%.1f, %.1f) @ %.1f°",
                        current.x(), current.y(), Math.toDegrees(current.heading()));
            }
            if (limelight != null) {
                boolean connected = isLimelightConnected();
                opMode.telemetry.addData("Limelight", connected ? "CONNECTED" : "WAITING / CHECK CABLE");
                if (connected) {
                    opMode.telemetry.addData("AprilTags Seen", getValidTagCount());
                }
            }
            opMode.telemetry.update();
            opMode.sleep(50);
        }
    }

    public void transferHoldBack() {
        if (transferUsingEncoder) {
            transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            transferUsingEncoder = false;
        }
        transfer.setPower(-0.2);
    }

    public void transferFeed() {
        if (!transferUsingEncoder) {
            transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            transferUsingEncoder = true;
        }
        transfer.setVelocity(transferVelocity);
    }

    public Command shooterOn() {
        return instant(() -> shooter.setVelocity(shooterVelocity));
    }

    public Command startShooting() {
        return parallel(
                instant(() -> intake.setVelocity(intakeVelocity)),
                instant(this::transferFeed)
        );
    }

    public Command stopFeed() {
        return parallel(
                instant(() -> intake.setPower(0)),
                instant(() -> transfer.setPower(0))
        );
    }

    public Command stopShooting() {
        return parallel(
                instant(() -> intake.setPower(0)),
                instant(() -> transfer.setPower(0)),
                instant(() -> shooter.setPower(0))
        );
    }

    public Command intakeOn() {
        return instant(() -> {
            intake.setVelocity(intakeVelocity);
            transferHoldBack();
        });
    }

    public Command flowerUp() {
        return instant(() -> flowerMechanism.setPosition(flowerUpPos));
    }

    public Command flowerDown() {
        return instant(() -> flowerMechanism.setPosition(flowerDownPos));
    }

    public Command flowerTo(double position) {
        return instant(() -> flowerMechanism.setPosition(position));
    }

    public Command waitForShooterReady(double timeoutSec) {
        return sequential(
                instant(shooterSpinTimer::reset),
                waitUntil(() -> (shooter.getVelocity() > (shooterVelocity - 100)) || shooterSpinTimer.seconds() > timeoutSec)
        );
    }

    public Command executeShotSequence() {
        return sequential(
                waitForShooterReady(0.8),
                waitMs(200),
                startShooting(),
                waitMs(1500),
                stopShooting()
        );
    }

    public Command followWithTimeout(Follower follower, Path path, double timeoutSec) {
        ElapsedTime pathTimer = new ElapsedTime();
        return sequential(
                instant(pathTimer::reset),
                follow(follower, path).until(() -> pathTimer.seconds() > timeoutSec)
        );
    }

    public double getShooterVelocity() {
        return shooter.getVelocity();
    }

    /** Returns the number of valid AprilTags (ID != -1) currently detected by a connected Limelight. */
    public int getValidTagCount() {
        if (limelight == null || !limelight.isConnected()) return 0;
        ensureLimelightPipeline();
        try {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
                if (fiducials != null && !fiducials.isEmpty()) {
                    @SuppressWarnings("ReassignedVariable")
                    int count = 0;
                    for (LLResultTypes.FiducialResult fiducial : fiducials) {
                        if (fiducial != null && fiducial.getFiducialId() != -1) {
                            count++;
                        }
                    }
                    return count;
                }
            }
        } catch (Exception ignored) {
        }
        return 0;
    }

    public boolean isGoalUp() {
        return getValidTagCount() > 0;
    }

    public void stopLimelight() {
        if (limelight != null) {
            limelight.stop();
        }
    }

    /** Safely clears Scheduler memory, caches final finite pose, stops motors, and halts Limelight. */
    public void shutdown(Follower follower) {
        Scheduler.reset();
        if (follower != null) {
            cachePose(follower.pose());
            try {
                follower.stop();
            } catch (Exception ignored) {
            }
        }
        try {
            shooter.setPower(0);
            intake.setPower(0);
            transfer.setPower(0);
        } catch (Exception ignored) {
        }
        stopLimelight();
    }

    public static void cachePose(Pose pose) {
        if (pose != null
                && Double.isFinite(pose.x())
                && Double.isFinite(pose.y())
                && Double.isFinite(pose.heading())
                && (pose.x() != 0 || pose.y() != 0)) {
            PoseStorage.currentPose = pose;
            PoseStorage.hasAutoPose = true;
        }
    }
}
