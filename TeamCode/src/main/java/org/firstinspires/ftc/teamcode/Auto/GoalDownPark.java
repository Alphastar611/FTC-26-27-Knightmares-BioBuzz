package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "GoalDownPark", group = "Goal Down")
public class GoalDownPark extends LinearOpMode {

    private final ElapsedTime autoTimer = new ElapsedTime();
    private boolean tagDetected = false;

    private Follower follower;
    private AutoMechanisms mech;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.3255, 134.2946, 270);
    private final Pose parkBuffer = poseFactory.of(58.9942, 114.9753, -180);
    private final Pose parkBufferHeading = poseFactory.of(58.9942, 114.9753, 270);
    private final Pose park = poseFactory.of(10.2807, 118.5632, 270);

    public Path emergencyParkBuffer() {
        return Paths.line(start, parkBuffer).constant(parkBufferHeading);
    }

    public Path park() {
        return Paths.line(parkBuffer, park).constant(park);
    }

    public Command autoRoutine() {
        return sequential(
                instant(() -> {
                    autoTimer.reset();
                    tagDetected = false;
                }),

                // Step 1: Spin up shooter and wait until tag is seen or 25s timeout
                mech.shooterOn(),
                mech.flowerTo(0.25),
                waitUntil(() -> {
                    if (mech.isGoalUp()) {
                        tagDetected = true;
                        return true;
                    }
                    return autoTimer.seconds() >= 25.0;
                }),

                // Step 2: Shoot preloaded element only if goal tag was detected; otherwise stop immediately
                conditional(
                        () -> tagDetected,
                        sequential(
                                waitMs(500),
                                mech.flowerUp(),
                                mech.startShooting(),
                                waitMs(1500),
                                mech.stopShooting()
                        ),
                        parallel(
                                mech.stopShooting(),
                                mech.flowerUp()
                        )
                ),

                // Step 3: Park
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

        // Instantly cache start pose on init
        AutoMechanisms.cachePose(follower.pose());

        mech = new AutoMechanisms(
                hardwareMap,
                100, 15,
                1460, 2400, 2800,
                0.025, 0.35, 0.025,
                0.52,
                true
        );

        telemetry.setMsTransmissionInterval(100);
        ElapsedTime telemetryTimer = new ElapsedTime();

        try {
            waitForStart();
            if (isStopRequested()) return;

            schedule(autoRoutine());
            telemetryTimer.reset();

            //noinspection WhileCanBeDoWhile
            while (opModeIsActive()) {
                mech.clearBulkCache();
                follower.update();
                Scheduler.execute();

                Pose current = follower.pose();
                AutoMechanisms.cachePose(current);

                if (telemetryTimer.milliseconds() >= 150) {
                    if (current != null) {
                        telemetry.addData("x", current.x());
                        telemetry.addData("y", current.y());
                        telemetry.addData("heading (deg)", Math.toDegrees(current.heading()));
                    }
                    telemetry.addData("Shooter Velocity", mech.getShooterVelocity());
                    telemetry.addData("Limelight Target Valid", mech.isGoalUp());
                    telemetry.addData("Auto Timer", String.format("%.1fs", autoTimer.seconds()));

                    if (follower.currentPath() != null) {
                        telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                        telemetry.addData("Path number", follower.pathIndex());
                    }

                    telemetry.update();
                    telemetryTimer.reset();
                }
            }
        } finally {
            AutoMechanisms.cachePose(follower.pose());
            mech.stopLimelight();
        }
    }
}
