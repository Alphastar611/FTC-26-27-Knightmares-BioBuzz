package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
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
 * Shared Autonomous helper class for mechanism motors, servos, Limelight 3A AprilTag vision,
 * PedroPathing Ivy command builders, REV Hub manual bulk caching, and TeleOp pose handoff.
 */
public class AutoMechanisms {

    // Hardware devices
    public final DcMotorEx shooter;
    public final DcMotorEx intake;
    public final DcMotorEx transfer;
    public final Servo flowerMechanism;
    public final ServoImplEx turret;
    public final Limelight3A limelight;

    private final boolean limelightRequested;
    private final List<LynxModule> hubs;

    // Configurable mechanism speeds (ticks/sec) and servo presets
    public int shooterVelocity;
    public int intakeVelocity;
    public int transferVelocity;
    public double flowerUpPos;
    public double flowerDownPos;

    // Internal timers and state
    private final ElapsedTime shooterSpinTimer = new ElapsedTime();
    private final ElapsedTime pipelineRetryTimer = new ElapsedTime();
    private boolean transferUsingEncoder = true;
    private boolean pipelineConfigured = false;
    private boolean pipelineAttempted = false;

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

        // 1. Enable manual sensor bulk caching on all REV Hubs for fast Autonomous loops
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // 2. Map and configure mechanism motors
        shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        intake = hardwareMap.get(DcMotorEx.class, "Intake");
        transfer = hardwareMap.get(DcMotorEx.class, "Transfer");
        flowerMechanism = hardwareMap.get(Servo.class, "Flower Mechanism");
        turret = hardwareMap.get(ServoImplEx.class, "Turret");

        setupVelocityMotor(shooter, DcMotor.Direction.REVERSE, shooterP, shooterF);
        setupVelocityMotor(intake, DcMotor.Direction.REVERSE, 30.0, 16.0);
        setupVelocityMotor(transfer, DcMotor.Direction.FORWARD, 30.0, 14.0);

        // 3. Configure Turret and Flower servos (matches TeleOp RobotHardware PWM & directions)
        turret.setPwmRange(new PwmControl.PwmRange(500, 2500));
        turret.setDirection(Servo.Direction.REVERSE);
        turret.setPosition(initialTurretPos);

        flowerMechanism.setDirection(Servo.Direction.FORWARD);
        flowerMechanism.setPosition(initialFlowerPos);

        // 4. Initialize Limelight 3A if used by this Autonomous routine
        this.limelightRequested = useLimelight;
        if (useLimelight) {
            // tryGet prevents an OpMode crash if the Limelight USB cable is unplugged
            limelight = hardwareMap.tryGet(Limelight3A.class, "Ethernet Device");
            if (limelight != null) {
                limelight.setPollRateHz(50);
                limelight.start();
                ensureLimelightPipeline();
            }
        } else {
            limelight = null;
        }
    }

    private void setupVelocityMotor(DcMotorEx motor, DcMotor.Direction direction, double kP, double kF) {
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setVelocityPIDFCoefficients(kP, 0.0, 0.0, kF);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /** Clears each REV Hub's bulk sensor cache once at the start of every control loop. */
    public void clearBulkCache() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    /**
     * Confirms the Limelight is running AprilTag pipeline 0 once connected.
     * Waits until isConnected() is true first so an unplugged cable never stalls the robot.
     */
    public void ensureLimelightPipeline() {
        if (limelight == null || pipelineConfigured || !limelight.isConnected()) {
            return;
        }

        // If the camera's live result already reports pipeline 0, no switch request is needed
        LLResult latest = limelight.getLatestResult();
        if (latest != null && latest.getTimestamp() > 0.0 && latest.getPipelineIndex() == 0) {
            pipelineConfigured = true;
            return;
        }

        // Otherwise request pipeline 0 (throttled to at most once every 500ms)
        if (!pipelineAttempted || pipelineRetryTimer.milliseconds() >= 500.0) {
            pipelineAttempted = true;
            pipelineRetryTimer.reset();
            if (limelight.pipelineSwitch(0)) {
                pipelineConfigured = true;
            }
        }
    }

    public boolean isLimelightConnected() {
        return limelight != null && limelight.isConnected();
    }

    /**
     * Runs during the pre-start INIT phase to keep Follower odometry fresh and display
     * live pose and Limelight AprilTag diagnostics on the Driver Station.
     */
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
                opMode.telemetry.addData(
                        "Start Pose",
                        "(%.1f, %.1f) @ %.1f°",
                        current.x(),
                        current.y(),
                        Math.toDegrees(current.heading())
                );
            }
            if (limelight != null) {
                boolean connected = isLimelightConnected();
                opMode.telemetry.addData("Limelight", connected ? "CONNECTED" : "WAITING / CHECK CABLE");
                if (connected) {
                    opMode.telemetry.addData("AprilTags Seen", getValidTagCount());
                }
            } else if (limelightRequested) {
                opMode.telemetry.addData("Limelight", "NOT IN CONFIG (FALLBACK)");
            }
            opMode.telemetry.update();
            opMode.sleep(50);
        }
    }

    // --- Direct Mechanism Control Helpers ---

    /** Gently spins the Transfer wheel backward so intaken elements don't hit the flywheel early. */
    public void transferHoldBack() {
        if (transferUsingEncoder) {
            transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            transferUsingEncoder = false;
        }
        transfer.setPower(-0.2);
    }

    /** Feeds game elements forward into the Shooter using closed-loop velocity control. */
    public void transferFeed() {
        if (!transferUsingEncoder) {
            transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            transferUsingEncoder = true;
        }
        transfer.setVelocity(transferVelocity);
    }

    /** Stops the Transfer motor cleanly regardless of its current encoder run mode. */
    public void transferStop() {
        if (transferUsingEncoder) {
            transfer.setVelocity(0.0);
        } else {
            transfer.setPower(0.0);
        }
    }

    // --- Ivy Autonomous Command Builders ---

    /** Command: Spin up the Shooter flywheel to shooterVelocity. */
    public Command shooterOn() {
        return instant(() -> shooter.setVelocity(shooterVelocity));
    }

    /** Command: Feed game elements into the Shooter using both Intake and Transfer. */
    public Command startShooting() {
        return instant(() -> {
            intake.setVelocity(intakeVelocity);
            transferFeed();
        });
    }

    /** Command: Stop Intake and Transfer while leaving the Shooter flywheel spinning. */
    public Command stopFeed() {
        return instant(() -> {
            intake.setVelocity(0.0);
            transferStop();
        });
    }

    /** Command: Stop Intake, Transfer, and Shooter flywheel completely. */
    public Command stopShooting() {
        return instant(() -> {
            intake.setVelocity(0.0);
            transferStop();
            shooter.setVelocity(0.0);
        });
    }

    /** Command: Run Intake forward while holding elements back from the flywheel with Transfer. */
    public Command intakeOn() {
        return instant(() -> {
            intake.setVelocity(intakeVelocity);
            transferHoldBack();
        });
    }

    /** Command: Raise the Flower mechanism to its UP preset. */
    public Command flowerUp() {
        return instant(() -> flowerMechanism.setPosition(flowerUpPos));
    }

    /** Command: Lower the Flower mechanism to its DOWN preset. */
    public Command flowerDown() {
        return instant(() -> flowerMechanism.setPosition(flowerDownPos));
    }

    /** Command: Move the Flower servo to a specific normalized position [0.0, 1.0]. */
    public Command flowerTo(double position) {
        return instant(() -> flowerMechanism.setPosition(position));
    }

    /** Command: Wait until the flywheel is within 100 ticks/sec of target speed (or timeout expires). */
    public Command waitForShooterReady(double timeoutSec) {
        return sequential(
                instant(shooterSpinTimer::reset),
                waitUntil(() -> (shooter.getVelocity() > (shooterVelocity - 100))
                        || shooterSpinTimer.seconds() > timeoutSec)
        );
    }

    /** Command: Complete firing sequence (wait for spin-up, settle 200ms, feed 1.5s, stop). */
    public Command executeShotSequence() {
        return sequential(
                waitForShooterReady(0.8),
                waitMs(200),
                startShooting(),
                waitMs(1500),
                stopShooting()
        );
    }

    /** Command: Follow a path, moving on automatically if it takes longer than timeoutSec. */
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

    // --- Limelight AprilTag Detection ---

    /** Returns how many valid AprilTags (fiducial ID != -1) the Limelight currently sees. */
    public int getValidTagCount() {
        if (limelight == null || !limelight.isConnected()) {
            return 0;
        }
        ensureLimelightPipeline();
        try {
            LLResult result = limelight.getLatestResult();
            return countValidFiducials(result);
        } catch (Exception ignored) {
            return 0;
        }
    }

    @SuppressWarnings("ReassignedVariable")
    private static int countValidFiducials(LLResult result) {
        if (result == null || !result.isValid()) {
            return 0;
        }
        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) {
            return 0;
        }
        int count = 0;
        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            if (fiducial != null && fiducial.getFiducialId() != -1) {
                count++;
            }
        }
        return count;
    }

    /** Returns true when at least one goal AprilTag is visible (indicating the goal is tipped up). */
    public boolean isGoalUp() {
        return getValidTagCount() > 0;
    }

    public void stopLimelight() {
        if (limelight != null) {
            limelight.stop();
        }
    }

    // --- Cleanup & Pose Handoff ---

    /** Resets the Ivy command scheduler, saves final pose for TeleOp, and stops all hardware. */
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
            shooter.setVelocity(0.0);
            shooter.setPower(0.0);
            intake.setVelocity(0.0);
            intake.setPower(0.0);
            transferStop();
            transfer.setPower(0.0);
        } catch (Exception ignored) {
        }
        stopLimelight();
    }

    /** Saves a valid, non-zero PedroPathing pose into PoseStorage for MainTeleOp handoff. */
    public static void cachePose(Pose pose) {
        if (pose != null
                && Double.isFinite(pose.x())
                && Double.isFinite(pose.y())
                && Double.isFinite(pose.heading())
                && (pose.x() != 0.0 || pose.y() != 0.0)) {
            PoseStorage.currentPose = pose;
            PoseStorage.hasAutoPose = true;
        }
    }
}
