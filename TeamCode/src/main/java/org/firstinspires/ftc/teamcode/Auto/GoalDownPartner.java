package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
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

@Autonomous(name = "GoalDownPartner", group = "Goal Down")
public class GoalDownPartner extends LinearOpMode {

    private final ElapsedTime autoTimer = new ElapsedTime();
    private boolean tagDetected = false;

    private Follower follower;
    private AutoMechanisms mech;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.3255, 134.2946, 270);
    private final Pose flowerBuffer = poseFactory.of(47.1201, 119.2263, 90);
    private final Pose flowerCollect = poseFactory.of(46.75, 128, 90);
    private final Pose shoot2BufferStart = poseFactory.of(46.75, 128, 90);
    private final Pose shoot2Buffer = poseFactory.of(58.6086, 111.2842, 270);
    private final Pose shoot2 = poseFactory.of(60, 130, 270);
    private final Pose waiting = poseFactory.of(62.1321, 58.8907, 270);
    private final Pose parkBuffer = poseFactory.of(58.9942, 114.9753, -180);
    private final Pose parkBufferHeading = poseFactory.of(58.9942, 114.9753, 270);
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
        return Paths.line(waiting, parkBuffer).constant(parkBufferHeading);
    }

    public Path emergencyParkBuffer() {
        return Paths.line(start, parkBuffer).constant(parkBufferHeading);
    }

    public Path park() {
        return Paths.line(parkBuffer, park).constant(park);
    }

    public Command autoRoutine() {
        Command normalBranch = sequential(
                waitMs(500),
                mech.flowerUp(),
                mech.startShooting(),
                waitMs(1500),
                mech.stopShooting(),

                follow(follower, flowerBuffer()),
                mech.flowerDown(),
                mech.intakeOn(),
                waitMs(250),
                mech.followWithTimeout(follower, flowerCollect(), 0.5),
                waitMs(1000),

                mech.shooterOn(),
                follow(follower, shoot2Buffer()),
                follow(follower, shoot2()),
                mech.waitForShooterReady(0.8),
                mech.startShooting(),
                waitMs(1500),
                mech.flowerUp(),
                mech.stopShooting(),

                follow(follower, waitingPath()),
                waitUntil(() -> autoTimer.seconds() >= 25.0),

                follow(follower, returnPose()),
                follow(follower, park())
        );

        Command emergencyParkBranch = sequential(
                mech.stopShooting(),
                mech.flowerUp(),
                follow(follower, emergencyParkBuffer()),
                follow(follower, park())
        );

        return sequential(
                instant(() -> {
                    autoTimer.reset();
                    tagDetected = false;
                }),

                mech.shooterOn(),
                mech.flowerTo(0.25),
                waitUntil(() -> {
                    if (mech.isGoalUp()) {
                        tagDetected = true;
                        return true;
                    }
                    return autoTimer.seconds() >= 25.0;
                }),

                conditional(() -> tagDetected, normalBranch, emergencyParkBranch)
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
            mech.waitForStartReady(this, follower);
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
            mech.shutdown(follower);
        }
    }
}
