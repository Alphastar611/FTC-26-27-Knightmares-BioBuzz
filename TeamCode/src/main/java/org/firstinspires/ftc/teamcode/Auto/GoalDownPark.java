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

@Autonomous(name = "GoalDownPark", group = "Goal Down")
public class GoalDownPark extends LinearOpMode {

    private final ElapsedTime autoTimer = new ElapsedTime();
    private boolean tagDetected = false;

    final int shooterVelocity = 1460;
    final int intakeVelocity = 2400;
    final int transferVelocity = 2800;
    final double flowerUp = 0.025;

    private Follower follower;
    private DcMotor Shooter;
    private DcMotor Intake;
    private DcMotor Transfer;
    private Servo FlowerMechanism;
    private Limelight3A limelight;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.3255, 134.2946, 270);
    private final Pose parkBuffer = poseFactory.of(58.9942, 114.9753, -180);
    private final Pose parkBufferSegment1Heading = poseFactory.of(58.9942, 114.9753, 270);
    private final Pose parkBufferSegment2Start = poseFactory.of(58.9942, 114.9753, 270);
    private final Pose parkBufferSegment2End = poseFactory.of(58.9942, 114.9753, 270);
    private final Pose park = poseFactory.of(10.2807, 118.5632, 270);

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

    private void transferFeed() {
        if (Transfer.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
            Transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        ((DcMotorEx) Transfer).setVelocity(transferVelocity);
    }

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

    public Command autoRoutine() {
        return sequential(
                instant(() -> {
                    autoTimer.reset();
                    tagDetected = false;
                }),

                // Step 1: Spin up shooter and wait until tag is seen or 25s timeout
                shooterOn(),
                instant(() -> FlowerMechanism.setPosition(0.25)),
                waitUntil(() -> {
                    if (isGoalUp()) {
                        tagDetected = true;
                        return true;
                    }
                    return autoTimer.seconds() >= 25.0;
                }),

                // Step 2: Shoot the preloaded element
                waitMs(500),
                instant(() -> FlowerMechanism.setPosition(0.025)),
                startShooting(),
                waitMs(1500),
                stopShooting(),

                // Step 3: Park immediately after shooting
                follow(follower, emergencyParkBuffer()),
                follow(follower, park())
        );
    }

    @SuppressLint("DefaultLocale")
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

        limelight = hardwareMap.get(Limelight3A.class, "Ethernet Device");
        limelight.pipelineSwitch(0);
        limelight.start();

        Shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        ((DcMotorEx) Shooter).setVelocityPIDFCoefficients(100, 0, 0, 15);
        Shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Shooter.setDirection(DcMotor.Direction.REVERSE);
        Shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        Intake.setDirection(DcMotor.Direction.REVERSE);
        Intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        ((DcMotorEx) Intake).setVelocityPIDFCoefficients(30, 0, 0, 16);
        Intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        Transfer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        ((DcMotorEx) Transfer).setVelocityPIDFCoefficients(30, 0, 0, 14);
        Transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        turret.setPosition(0.52);
        FlowerMechanism.setPosition(flowerUp);

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            // --- CONTINUOUSLY CACHE VALID POSE ---
            Pose current = follower.pose();
            if (current != null && (current.x() != 0 || current.y() != 0)) {
                PoseStorage.currentPose = current;
                PoseStorage.hasAutoPose = true;
            }

            boolean targetVisible = isGoalUp();

            assert current != null;
            telemetry.addData("x", current.x());
            telemetry.addData("y", current.y());
            telemetry.addData("heading", current.heading());
            telemetry.addData("Shooter Velocity", ((DcMotorEx) Shooter).getVelocity());
            telemetry.addData("Limelight Target Valid", targetVisible);
            telemetry.addData("Auto Timer", String.format("%.1fs", autoTimer.seconds()));

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        // --- FINAL SAFEGUARD CACHE UPON TERMINATION ---
        Pose finalPose = follower.pose();
        if (finalPose != null && (finalPose.x() != 0 || finalPose.y() != 0)) {
            PoseStorage.currentPose = finalPose;
            PoseStorage.hasAutoPose = true;
        }

        follower.update();
    }
}