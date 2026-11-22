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
    private boolean tagDetected = false;

    final int shooterVelocity = 1460;
    final int intakeVelocity = 2400;
    final int transferVelocity = 2800;
    private Follower follower;
    private DcMotor Shooter;
    private DcMotor Intake;
    private DcMotor Transfer;
    private Servo FlowerMechanism;
    private Limelight3A limelight;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(62.6188, 134.2946, 270);
    private final Pose wait = poseFactory.of(66, 72, 270);
    private final Pose shoot = poseFactory.of(62, 7.659, 90);
    private final Pose shootControl1 = poseFactory.of(92.1403, 78.9989, 0);
    private final Pose shootSegment1Heading = poseFactory.of(60.8944, 7.6005, 270);
    private final Pose shootSegment2Start = poseFactory.of(60.8944, 7.6005, -90);
    private final Pose shootSegment2End = poseFactory.of(60.8944, 7.6005, 90);
    private final Pose returnPose = poseFactory.of(66, 116, 180);
    private final Pose returnPoseSegment1Heading = poseFactory.of(62, 116, 270);
    private final Pose returnPoseSegment2Start = poseFactory.of(62, 116, 270);
    private final Pose returnPoseSegment2End = poseFactory.of(62, 116, 180);
    private final Pose park = poseFactory.of(18, 118, 180);

    public Path waiting() {
        return Paths.line(start, wait).constant(wait);
    }

    public Path shootPath() {
        return Paths.curve(start, shootControl1, shoot).heading(Interpolator.piecewise().until(0.8, Interpolator.constant(shootSegment1Heading)).until(1, Interpolator.linear(shootSegment2Start, shootSegment2End)));
    }

    public Path returnPose() {
        return Paths.line(shoot, returnPose).heading(Interpolator.piecewise().until(0.75, Interpolator.constant(returnPoseSegment1Heading)).until(1, Interpolator.linear(returnPoseSegment2Start, returnPoseSegment2End)));
    }

    public Path park() {
        return Paths.line(returnPose, park).constant(park);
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

    private void transferFeed() {
        if (Transfer.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
            Transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        ((DcMotorEx) Transfer).setVelocity(transferVelocity);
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

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> {
                    autoTimer.reset();
                    tagDetected = false;
                }),

                // Spin up shooter & set mechanism position while waiting for tag (up to 10s)
                shooterOn(),
                instant(() -> FlowerMechanism.setPosition(0.25)),
                waitUntil(() -> {
                    if (isGoalUp()) {
                        tagDetected = true;
                        return true;
                    }
                    return autoTimer.seconds() >= 10.0;
                }),

                // --- BRANCH A: TAG WAS DETECTED WITHIN 10 SECONDS ---
                waitMs(1000).until(() -> !tagDetected),

                // Shoot Pre-Load //
                instant(() -> {
                    if (tagDetected) {
                        FlowerMechanism.setPosition(0.025);
                    }
                }),
                startShooting().until(() -> !tagDetected),
                waitMs(1500).until(() -> !tagDetected),
                stopShooting().until(() -> !tagDetected),
                // Shoot Pre-Load //

                follow(follower, waiting()).until(() -> !tagDetected),
                waitMs(7500).until(() -> !tagDetected),
                follow(follower, returnPose()).until(() -> !tagDetected),
                follow(follower, park()).until(() -> !tagDetected),

                // --- BRANCH B: 10 SECONDS PASSED WITH NO TAG DETECTED ---
                instant(() -> {
                    if (!tagDetected) {
                        stopShooting();
                        FlowerMechanism.setPosition(0.025);
                    }
                }),
                shooterOn(),
                follow(follower, waiting()).until(() -> tagDetected),
                // Follow shoot path and wait until path finishes completely before proceeding
                follow(follower, shootPath()).until(() -> tagDetected),
                startShooting().until(() -> tagDetected),
                waitMs(1500).until(() -> tagDetected),
                stopShooting().until(() -> tagDetected),
                follow(follower, returnPose()).until(() -> tagDetected),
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
        FlowerMechanism.setPosition(0);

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