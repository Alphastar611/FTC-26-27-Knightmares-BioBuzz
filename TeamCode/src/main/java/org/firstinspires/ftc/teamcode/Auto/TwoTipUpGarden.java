package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "TwoTipUpGarden", group = "Goal Up")
public class TwoTipUpGarden extends LinearOpMode {

    private final ElapsedTime pathTimer = new ElapsedTime();
    private final ElapsedTime actionTimer = new ElapsedTime();
    private final ElapsedTime shooterSpinTimer = new ElapsedTime(); // Safety timer for shooter ramp-up
    private final ElapsedTime scanTimer = new ElapsedTime(); // Timer for minimum scan duration

    int shooterVelocity = 1500;
    int intakeVelocity = 1600;
    final int transferVelocity = 2000;
    final double flowerUp = 0.025;
    final double flowerDown = 0.6;
    private Follower follower;
    private DcMotor Shooter;
    private DcMotor Intake;
    private DcMotor Transfer;
    private Servo FlowerMechanism;
    private Limelight3A limelight;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Flag to track whether the extra check shot & flower detour should run
    private boolean shouldExtraShoot = false;

    private final Pose start = poseFactory.of(53.8534, 8.3578, 90);
    private final Pose shootPreload = poseFactory.of(34, 12, 65);
    private final Pose gardenBufferStart = poseFactory.of(34, 12, 65);
    private final Pose gardenBuffer = poseFactory.of(16, 20, 270);
    private final Pose gardenCollect = poseFactory.of(0, 6, 270);
    private final Pose score2 = poseFactory.of(34, 130, -55);
    private final Pose score2Control1 = poseFactory.of(45, 16.7905, 0);
    private final Pose score2Segment1Heading = poseFactory.of(34, 130, 270);
    private final Pose score2Segment2Start = poseFactory.of(34, 130, -90);
    private final Pose score2Segment2End = poseFactory.of(34, 130, 300);
    private final Pose flower1BufferStart = poseFactory.of(34, 130, 300);
    private final Pose flower1Buffer = poseFactory.of(24, 50, 180);
    private final Pose flower1Collect = poseFactory.of(8, 50, 180);
    private final Pose score3 = poseFactory.of(34, 130, -55);
    private final Pose score3Control1 = poseFactory.of(45, 69.429, 0);
    private final Pose score3Segment1Start = poseFactory.of(34, 130, 180);
    private final Pose score3Segment1End = poseFactory.of(34, 130, 210);
    private final Pose score3Segment3Start = poseFactory.of(34, 130, -93.4927);
    private final Pose score3Segment3End = poseFactory.of(34, 130, 300);
    private final Pose flower2BufferStart = poseFactory.of(34, 130, 300);
    private final Pose flower2Buffer = poseFactory.of(46.75, 120, 90);
    private final Pose flower2Collect = poseFactory.of(50, 134, 90);
    private final Pose shoot4Start = poseFactory.of(50, 134, 90);
    private final Pose shoot4 = poseFactory.of(34, 130, 300);
    private final Pose shoot4Control1 = poseFactory.of(39.4855, 117.5357, 0);
    private final Pose parkStart = poseFactory.of(34, 130, 300);
    private final Pose park = poseFactory.of(12, 120, 270);

    public Path shootPreload() {
        return Paths.line(start, shootPreload).linear(start, shootPreload);
    }

    public Path gardenBuffer() {
        return Paths.line(gardenBufferStart, gardenBuffer).linear(gardenBufferStart, gardenBuffer);
    }

    public Path gardenCollect() {
        return Paths.line(gardenBuffer, gardenCollect).constant(gardenCollect);
    }

    public Path checkGoal() {
        return Paths.line(gardenCollect, shootPreload).linear(gardenCollect, shootPreload);
    }

    public Path score2() {
        return Paths.curve(gardenCollect, score2Control1, score2).heading(Interpolator.piecewise().until(0.5, Interpolator.constant(score2Segment1Heading)).until(1, Interpolator.linear(score2Segment2Start, score2Segment2End)));
    }

    public Path flower1Buffer() {
        return Paths.line(flower1BufferStart, flower1Buffer).linear(flower1BufferStart, flower1Buffer);
    }

    public Path flower1Collect() {
        return Paths.line(flower1Buffer, flower1Collect).constant(flower1Collect);
    }

    public Path score3() {
        return Paths.curve(flower1Collect, score3Control1, score3).heading(Interpolator.piecewise().until(0.125, Interpolator.linear(score3Segment1Start, score3Segment1End)).until(0.75, Interpolator.tangent.reverse()).until(1, Interpolator.linear(score3Segment3Start, score3Segment3End)));
    }

    public Path flower2Buffer() {
        return Paths.line(flower2BufferStart, flower2Buffer).linear(flower2BufferStart, flower2Buffer);
    }

    public Path flower2Collect() {
        return Paths.line(flower2Buffer, flower2Collect).constant(flower2Collect);
    }

    public Path shoot4() {
        return Paths.curve(shoot4Start, shoot4Control1, shoot4).linear(shoot4Start, shoot4);
    }

    public Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }

    private Command followWithTimeout(Path path, double timeoutSec) {
        return sequential(
                instant(pathTimer::reset),
                follow(follower, path).until(() -> pathTimer.seconds() > timeoutSec)
        );
    }

    private Command stopShooting() {
        return parallel(
                instant(() -> Intake.setPower(0)),
                instant(() -> Transfer.setPower(0)),
                instant(() -> Shooter.setPower(0))
        );
    }

    private Command startShooting() {
        return parallel(
                instant(() -> ((DcMotorEx) Intake).setVelocity(intakeVelocity)),
                instant(this::transferFeed)
        );
    }

    private Command shooterOn() {
        return instant(() -> ((DcMotorEx) Shooter).setVelocity(shooterVelocity));
    }

    private void transferHoldBack() {
        Transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Transfer.setPower(-0.2);
    }

    private void transferFeed() {
        if (Transfer.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
            Transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        ((DcMotorEx) Transfer).setVelocity(transferVelocity);
    }

    private Command intakeOn() {
        return instant(() -> {
            ((DcMotorEx) Intake).setVelocity(intakeVelocity);
            transferHoldBack();
        });
    }

    private Command flowerDown() {
        return instant(() -> FlowerMechanism.setPosition(flowerDown));
    }

    private Command flowerUp() {
        return instant(() -> FlowerMechanism.setPosition(flowerUp));
    }

    // Check if Limelight sees a valid target
    private boolean isGoalUp() {
        LLResult result = limelight.getLatestResult();
        return result != null && result.isValid();
    }

    // Reusable shot sequence with optimized velocity threshold and safety timeout
    private Command executeShotSequence() {
        return sequential(
                instant(shooterSpinTimer::reset),
                waitUntil(() -> (((DcMotorEx) Shooter).getVelocity() > (shooterVelocity - 100)) || shooterSpinTimer.seconds() > 0.8),
                waitMs(200),
                startShooting(),
                waitMs(1500),
                stopShooting()
        );
    }

    // Autonomous routine with smart conditional branching and merging
    public Command autoRoutine() {
        return sequential(
                // Shoot Pre-Load //
                shooterOn(),
                follow(follower, shootPreload()),
                instant(shooterSpinTimer::reset),
                waitUntil(() -> (((DcMotorEx) Shooter).getVelocity() > (shooterVelocity - 100)) || shooterSpinTimer.seconds() > 0.8),
                startShooting(),
                waitMs(1500),
                stopShooting(),
                // Shoot Pre-Load //

                // Drive to garden //
                follow(follower, gardenBuffer()),
                instant(() -> intakeVelocity = 2400),
                intakeOn(),
                // Drive to garden //

                // Grab from garden //
                followWithTimeout(gardenCollect(), 1),
                waitMs(250),
                instant(() -> shooterVelocity = 1500),
                shooterOn(),

                // Drive to check goal position
                instant(() -> FlowerMechanism.setPosition(0.3)),
                follow(follower, checkGoal()),

                // --- 1. SCAN FOR 1 SECOND & EVALUATE LIMELIGHT ---
                instant(scanTimer::reset),
                waitUntil(() -> scanTimer.seconds() >= 1.0),
                instant(() -> {
                    shouldExtraShoot = isGoalUp();
                    if (shouldExtraShoot) {
                        FlowerMechanism.setPosition(0.025);
                        shooterSpinTimer.reset();
                    }
                }),
                waitUntil(() -> !shouldExtraShoot || (((DcMotorEx) Shooter).getVelocity() > (shooterVelocity - 100)) || shooterSpinTimer.seconds() > 0.8),

                instant(() -> {
                    if (shouldExtraShoot) {
                        ((DcMotorEx) Intake).setVelocity(intakeVelocity);
                        transferFeed();
                        actionTimer.reset();
                    }
                }),
                waitUntil(() -> !shouldExtraShoot || actionTimer.seconds() >= 1.5),

                instant(() -> {
                    if (shouldExtraShoot) {
                        Intake.setPower(0);
                        Transfer.setPower(0);
                        FlowerMechanism.setPosition(0.025);
                    }
                }),
                // ------------------------------------------

                // --- 2. DETOUR FLOWER 1 (Runs ONLY if extra shot occurred) ---
                follow(follower, flower1Buffer()).until(() -> !shouldExtraShoot),
                flowerDown().until(() -> !shouldExtraShoot),
                intakeOn().until(() -> !shouldExtraShoot),
                waitMs(250).until(() -> !shouldExtraShoot),
                followWithTimeout(flower1Collect(), 0.5).until(() -> !shouldExtraShoot),
                waitMs(1500).until(() -> !shouldExtraShoot),
                shooterOn().until(() -> !shouldExtraShoot),
                // -------------------------------------------------------------

                // --- 3. SCORE 2 (Runs ONLY if extra shot did NOT occur) ---
                instant(() -> FlowerMechanism.setPosition(0.3)),
                follow(follower, score2()).until(() -> shouldExtraShoot),
                executeShotSequence().until(() -> shouldExtraShoot),
                // ---------------------------------------------------------

                // --- 4. STANDARD FLOWER 1 (Runs ONLY if extra shot did NOT occur) ---
                follow(follower, flower1Buffer()).until(() -> shouldExtraShoot),
                flowerDown().until(() -> shouldExtraShoot),
                intakeOn().until(() -> shouldExtraShoot),
                waitMs(250).until(() -> shouldExtraShoot),
                followWithTimeout(flower1Collect(), 0.5).until(() -> shouldExtraShoot),
                waitMs(1500).until(() -> shouldExtraShoot),
                shooterOn().until(() -> shouldExtraShoot),
                // -------------------------------------------------------------------

                // === MERGED PATH FROM SCORE 3 ONWARDS ===

                // Score for the third time //
                instant(() -> shooterVelocity = 1480),
                follow(follower, score3()),
                flowerUp(),
                executeShotSequence(),
                // Score for the third time //

                // Drive to the second flower //
                follow(follower, flower2Buffer()),
                flowerDown(),
                waitMs(250),
                intakeOn(),
                // Drive to the second flower //

                // Grab out of the second flower //
                followWithTimeout(flower2Collect(), 0.5),
                waitMs(1500),
                shooterOn(),
                // Grab out of the second flower //

                // Score for the fourth time //
                follow(follower, shoot4()),
                instant(shooterSpinTimer::reset),
                waitUntil(() -> (((DcMotorEx) Shooter).getVelocity() > (shooterVelocity - 100)) || shooterSpinTimer.seconds() > 0.8),
                waitMs(500),
                flowerUp(),
                startShooting(),
                waitMs(1000),
                stopShooting(),
                // Score for the fourth time //

                // Park //
                follow(follower, park())
                // Park //
        );
    }

    @Override
    public void runOpMode() {

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // --- INSTANTLY CACHE RAW START POSE ON INIT ---
        PoseStorage.currentPose = follower.pose();
        PoseStorage.hasAutoPose = true;

        Shooter = hardwareMap.get(DcMotor.class, "Shooter");
        Intake = hardwareMap.get(DcMotor.class, "Intake");
        Transfer = hardwareMap.get(DcMotor.class, "Transfer");
        FlowerMechanism = hardwareMap.get(Servo.class, "Flower Mechanism");
        Servo turret = hardwareMap.get(Servo.class, "Turret");

        // Initialize Limelight
        limelight = hardwareMap.get(Limelight3A.class, "Ethernet Device");
        limelight.pipelineSwitch(0);
        limelight.start();

        // Shooter //
        Shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        ((DcMotorEx) Shooter).setVelocityPIDFCoefficients(50, 0, 0, 15);
        Shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Shooter.setDirection(DcMotor.Direction.REVERSE);
        Shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Shooter //

        // Intake //
        Intake.setDirection(DcMotor.Direction.REVERSE);
        Intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        ((DcMotorEx) Intake).setVelocityPIDFCoefficients(30, 0, 0, 16);
        Intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // Intake //

        // Transfer //
        Transfer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        ((DcMotorEx) Transfer).setVelocityPIDFCoefficients(30, 0, 0, 14);
        Transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // Transfer //

        turret.setPosition(0.52);
        FlowerMechanism.setPosition(0);

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            // --- ONLY CACHE IF WE ARE ACTIVELY RUNNING AND POSE IS VALID ---
            Pose current = follower.pose();
            if (!isStopRequested() && (current.x() != 0 || current.y() != 0)) {
                PoseStorage.currentPose = current;
                PoseStorage.hasAutoPose = true;
            }

            LLResult result = limelight.getLatestResult();
            boolean targetVisible = result != null && result.isValid();

            telemetry.addData("x", current.x());
            telemetry.addData("y", current.y());
            telemetry.addData("heading", current.heading());
            telemetry.addData("Shooter Velocity", ((DcMotorEx) Shooter).getVelocity());
            telemetry.addData("Limelight Target Valid", targetVisible);

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        // Final safety check outside the loop upon termination
        Pose finalPose = follower.pose();
        if (finalPose.x() != 0 || finalPose.y() != 0) {
            PoseStorage.currentPose = finalPose;
            PoseStorage.hasAutoPose = true;
        }

        follower.update();
    }
}