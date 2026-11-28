package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import android.annotation.SuppressLint;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@Autonomous(name = "GoalDownPartner", group = "Goal Down")
public class GoalDownPartner extends LinearOpMode {

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime pathTimer = new ElapsedTime();
    private boolean tagDetected = false;

    final int shooterVelocity = 1460;
    final int intakeVelocity = 2400;
    final int transferVelocity = 2800;
    final double flowerUp = 0.025;
    final double flowerDown = 0.35;

    private Follower follower;
    private DcMotor Shooter;
    private DcMotor Intake;
    private DcMotor Transfer;
    private Servo FlowerMechanism;
    private Limelight3A limelight;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.3255, 134.2946, 270);
    private final Pose flowerBuffer = poseFactory.of(47.1201, 119.2263, 90);
    private final Pose flowerCollect = poseFactory.of(46.75, 128, 90);
    private final Pose shoot2BufferStart = poseFactory.of(46.75, 128, 90);
    private final Pose shoot2Buffer = poseFactory.of(58.6086, 111.2842, 270);
    private final Pose shoot2 = poseFactory.of(60, 130, 270);
    private final Pose waiting = poseFactory.of(62.1321, 58.8907, 270);
    private final Pose parkBuffer = poseFactory.of(58.9942, 114.9753, -180);
    private final Pose parkBufferSegment1Heading = poseFactory.of(58.9942, 114.9753, 270);
    private final Pose parkBufferSegment2Start = poseFactory.of(58.9942, 114.9753, 270);
    private final Pose parkBufferSegment2End = poseFactory.of(58.9942, 114.9753, 270);
    private final Pose park = poseFactory.of(10.2807, 118.5632, 270);

    public Path flowerBuffer() {
        return Paths.line(start, flowerBuffer).linear(start, flowerBuffer);
    }

    public Path flowerCollect() {
        return Paths.line(flowerBuffer, flowerCollect).constant(flowerCollect);
    }

    public Path shoot2Buffer() {
        return Paths.line(shoot2BufferStart, shoot2Buffer).linear(shoot2BufferStart, shoot2Buffer);
    }

    public Path shoot2() {
        return Paths.line(shoot2Buffer, shoot2).constant(shoot2);
    }

    public Path waitingPath() {
        return Paths.line(shoot2, waiting).constant(waiting);
    }

    public Path returnPose() {
        return Paths.line(waiting, parkBuffer).heading(Interpolator.piecewise().until(0.8, Interpolator.constant(parkBufferSegment1Heading)).until(1, Interpolator.linear(parkBufferSegment2Start, parkBufferSegment2End)));
    }

    // Alternate path directly from start pose to parkBuffer for emergency park
    public Path emergencyParkBuffer() {
        return Paths.line(start, parkBuffer).heading(Interpolator.piecewise().until(0.8, Interpolator.constant(parkBufferSegment1Heading)).until(1, Interpolator.linear(parkBufferSegment2Start, parkBufferSegment2End)));
    }

    public Path park() {
        return Paths.line(parkBuffer, park).constant(park);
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
        Transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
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

    private Command followWithTimeout(Path path) {
        return sequential(
                instant(pathTimer::reset),
                follow(follower, path).until(() -> pathTimer.seconds() > 0.5)
        );
    }

    // Bulletproof AprilTag check with null protection
    private boolean isGoalUp() {
        try {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
                if (fiducials != null && !fiducials.isEmpty()) {
                    for (LLResultTypes.FiducialResult fiducial : fiducials) {
                        if (fiducial != null && fiducial.getFiducialId() != -1) {
                            return true;
                        }
                    }
                }
            }
        } catch (Exception ignored) {}
        return false;
    }

    // Autonomous routine with 25s timeout safeguard and direct emergency park path
    public Command autoRoutine() {
        return sequential(
                instant(() -> {
                    autoTimer.reset();
                    tagDetected = false;
                }),

                // Step 1: Wait until tag is seen OR 25 seconds elapsed (5 seconds left)
                shooterOn(),
                instant(() -> FlowerMechanism.setPosition(0.25)),
                waitUntil(() -> {
                    if (isGoalUp()) {
                        tagDetected = true;
                        return true;
                    }
                    return autoTimer.seconds() >= 25.0;
                }),

                // --- BRANCH A: TAG DETECTED (Normal Run) ---
                waitMs(500).until(() -> !tagDetected),
                instant(() -> {
                    if (tagDetected) {
                        FlowerMechanism.setPosition(0.025);
                    }
                }),
                startShooting().until(() -> !tagDetected),
                waitMs(1500).until(() -> !tagDetected),
                stopShooting().until(() -> !tagDetected),

                // Step 2: Collect from flower
                follow(follower, flowerBuffer()).until(() -> !tagDetected),
                instant(() -> {
                    if (tagDetected) {
                        FlowerMechanism.setPosition(flowerDown);
                    }
                }).until(() -> !tagDetected),
                intakeOn().until(() -> !tagDetected),
                waitMs(250).until(() -> !tagDetected),
                followWithTimeout(flowerCollect()).until(() -> !tagDetected),
                waitMs(1000).until(() -> !tagDetected),

                // Step 3: Drive to shooting pose and shoot
                shooterOn().until(() -> !tagDetected),
                follow(follower, shoot2Buffer()).until(() -> !tagDetected),
                follow(follower, shoot2()).until(() -> !tagDetected),
                startShooting().until(() -> !tagDetected),
                waitMs(1500).until(() -> !tagDetected),
                instant(() -> {
                    if (tagDetected) {
                        FlowerMechanism.setPosition(0.025);
                    }
                }).until(() -> !tagDetected),
                stopShooting().until(() -> !tagDetected),

                // Step 4: Drive to waiting pose and wait until 5 seconds left (25 seconds elapsed)
                follow(follower, waitingPath()).until(() -> !tagDetected),
                waitUntil(() -> !tagDetected || autoTimer.seconds() >= 25.0),

                // Step 5: Park
                follow(follower, returnPose()).until(() -> !tagDetected),
                follow(follower, park()).until(() -> !tagDetected),

                // --- BRANCH B: TIMEOUT REACHED WITH NO TAG (5s left -> Emergency Park from Start) ---
                instant(() -> {
                    if (!tagDetected) {
                        stopShooting();
                        FlowerMechanism.setPosition(0.025);
                    }
                }),
                follow(follower, emergencyParkBuffer()).until(() -> tagDetected),
                follow(follower, park()).until(() -> tagDetected)
        );
    }

    @SuppressLint("DefaultLocale")
    @Override
    public void runOpMode() {

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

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
        ((DcMotorEx) Shooter).setVelocityPIDFCoefficients(100, 0, 0, 15);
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
        FlowerMechanism.setPosition(flowerUp);

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            boolean targetVisible = isGoalUp();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("Shooter Velocity", ((DcMotorEx) Shooter).getVelocity());
            telemetry.addData("Limelight Target Valid", targetVisible);
            telemetry.addData("Auto Timer", String.format("%.1fs", autoTimer.seconds()));

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }
}