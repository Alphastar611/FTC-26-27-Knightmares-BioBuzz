package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "TwoTipUpGarden", group = "Goal Up")
public class TwoTipUpGarden extends LinearOpMode {

    private final ElapsedTime scanTimer = new ElapsedTime();

    private Follower follower;
    private AutoMechanisms mech;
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

    private Command collectFlower1() {
        return sequential(
                follow(follower, flower1Buffer()),
                mech.flowerDown(),
                mech.intakeOn(),
                waitMs(250),
                mech.followWithTimeout(follower, flower1Collect(), 0.5),
                waitMs(1500),
                mech.shooterOn()
        );
    }

    // Autonomous routine with proper conditional branching and merging
    public Command autoRoutine() {
        Command extraShootAndDetourBranch = sequential(
                mech.flowerUp(),
                mech.waitForShooterReady(0.8),
                mech.startShooting(),
                waitMs(1500),
                parallel(mech.stopFeed(), mech.flowerUp()),
                collectFlower1()
        );

        Command score2AndStandardBranch = sequential(
                mech.flowerTo(0.3),
                follow(follower, score2()),
                mech.executeShotSequence(),
                collectFlower1()
        );

        return sequential(
                // Shoot Pre-Load
                mech.shooterOn(),
                follow(follower, shootPreload()),
                mech.waitForShooterReady(0.8),
                mech.startShooting(),
                waitMs(1500),
                mech.stopShooting(),

                // Drive to garden
                follow(follower, gardenBuffer()),
                instant(() -> mech.intakeVelocity = 2400),
                mech.intakeOn(),

                // Grab from garden
                mech.followWithTimeout(follower, gardenCollect(), 1.0),
                waitMs(250),
                instant(() -> mech.shooterVelocity = 1500),
                mech.shooterOn(),

                // Drive to check goal position
                mech.flowerTo(0.3),
                follow(follower, checkGoal()),

                // 1. Scan up to 1 second & latch Limelight detection immediately to save time and avoid flicker misses
                instant(() -> {
                    scanTimer.reset();
                    shouldExtraShoot = false;
                }),
                waitUntil(() -> {
                    if (mech.isGoalUp()) {
                        shouldExtraShoot = true;
                        return true;
                    }
                    return scanTimer.seconds() >= 1.0;
                }),

                // 2. Branch cleanly without running commands from the skipped branch
                conditional(() -> shouldExtraShoot, extraShootAndDetourBranch, score2AndStandardBranch),

                // === MERGED PATH FROM SCORE 3 ONWARDS ===

                // Score for the third time
                instant(() -> mech.shooterVelocity = 1480),
                mech.shooterOn(),
                follow(follower, score3()),
                mech.flowerUp(),
                mech.executeShotSequence(),

                // Drive to the second flower
                follow(follower, flower2Buffer()),
                mech.flowerDown(),
                waitMs(250),
                mech.intakeOn(),

                // Grab out of the second flower
                mech.followWithTimeout(follower, flower2Collect(), 0.5),
                waitMs(1500),
                mech.shooterOn(),

                // Score for the fourth time
                follow(follower, shoot4()),
                mech.waitForShooterReady(0.8),
                waitMs(500),
                mech.flowerUp(),
                mech.startShooting(),
                waitMs(1000),
                mech.stopShooting(),

                // Park
                follow(follower, park())
        );
    }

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
                50, 15,
                1500, 1600, 2000,
                0.025, 0.6, 0.0,
                0.52,
                true
        );

        telemetry.setMsTransmissionInterval(100);
        ElapsedTime telemetryTimer = new ElapsedTime();
        Command routine = autoRoutine();

        try {
            mech.waitForStartReady(this, follower);
            if (isStopRequested()) return;

            schedule(routine);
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
