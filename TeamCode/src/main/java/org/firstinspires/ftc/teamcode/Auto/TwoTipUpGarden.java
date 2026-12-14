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

/**
 * Multi-cycle Goal-Up Autonomous ("TwoTipUpGarden") with Limelight goal-state branching:
 *  1. Scores the preloaded element, then collects from the garden.
 *  2. Drives to the check-goal pose and scans with Limelight (up to 1.0s):
 *     - If goal AprilTag is visible: scores right away at the near goal, then collects Flower 1.
 *     - If goal is down: crosses to the opposite goal (score2) to score, then collects Flower 1.
 *  3. Merges both branches to score Flower 1 (score3), collect & score Flower 2 (shoot4), and park.
 */
@Autonomous(name = "TwoTipUpGarden", group = "Goal Up")
public class TwoTipUpGarden extends LinearOpMode {

    private final ElapsedTime scanTimer = new ElapsedTime();

    private Follower follower;
    private AutoMechanisms mech;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Latched true if the Limelight detects the near goal AprilTag during the 1.0s check
    private boolean shouldExtraShoot = false;

    // --- Field Waypoints (PedroPathing [0..144"] coordinates, degrees) ---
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

    // --- Path Definitions ---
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
        // Hold 270° through the first half of the cross-field curve, then rotate smoothly to 300°
        return Paths.curve(gardenCollect, score2Control1, score2).heading(
                Interpolator.piecewise()
                        .until(0.5, Interpolator.constant(score2Segment1Heading))
                        .until(1, Interpolator.linear(score2Segment2Start, score2Segment2End))
        );
    }

    public Path flower1Buffer() {
        return Paths.line(flower1BufferStart, flower1Buffer).linear(flower1BufferStart, flower1Buffer);
    }

    public Path flower1Collect() {
        return Paths.line(flower1Buffer, flower1Collect).constant(flower1Collect);
    }

    public Path score3() {
        // Three-stage heading profile while curving from Flower 1 to the far goal
        return Paths.curve(flower1Collect, score3Control1, score3).heading(
                Interpolator.piecewise()
                        .until(0.125, Interpolator.linear(score3Segment1Start, score3Segment1End))
                        .until(0.75, Interpolator.tangent.reverse())
                        .until(1, Interpolator.linear(score3Segment3Start, score3Segment3End))
        );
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

    /** Shared sub-sequence to approach and collect from Flower 1 at the end of either branch. */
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

    // --- Autonomous Command Sequence ---
    public Command autoRoutine() {
        // Branch A (Near goal is UP): Shoot immediately here, then go collect Flower 1
        Command extraShootAndDetourBranch = sequential(
                mech.flowerUp(),
                mech.waitForShooterReady(0.8),
                mech.startShooting(),
                waitMs(1500),
                parallel(mech.stopFeed(), mech.flowerUp()),
                collectFlower1()
        );

        // Branch B (Near goal is DOWN): Drive across to the far goal (score2) to shoot, then collect Flower 1
        Command score2AndStandardBranch = sequential(
                mech.flowerTo(0.3),
                follow(follower, score2()),
                mech.executeShotSequence(),
                collectFlower1()
        );

        return sequential(
                // 1. Score preloaded element
                mech.shooterOn(),
                follow(follower, shootPreload()),
                mech.waitForShooterReady(0.8),
                mech.startShooting(),
                waitMs(1500),
                mech.stopShooting(),

                // 2. Drive to the garden and collect elements
                follow(follower, gardenBuffer()),
                instant(() -> mech.intakeVelocity = 2400),
                mech.intakeOn(),
                mech.followWithTimeout(follower, gardenCollect(), 1.0),
                waitMs(250),
                instant(() -> mech.shooterVelocity = 1500),
                mech.shooterOn(),

                // 3. Drive to goal-check pose and scan Limelight for up to 1.0s
                mech.flowerTo(0.3),
                follow(follower, checkGoal()),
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

                // 4. Execute either the near-goal shot or cross-field shot, both ending at Flower 1
                conditional(() -> shouldExtraShoot, extraShootAndDetourBranch, score2AndStandardBranch),

                // --- Merged Sequence from Score 3 Onward ---

                // 5. Score Flower 1 element (3rd scoring cycle)
                instant(() -> mech.shooterVelocity = 1480),
                mech.shooterOn(),
                follow(follower, score3()),
                mech.flowerUp(),
                mech.executeShotSequence(),

                // 6. Drive to Flower 2 and collect
                follow(follower, flower2Buffer()),
                mech.flowerDown(),
                waitMs(250),
                mech.intakeOn(),
                mech.followWithTimeout(follower, flower2Collect(), 0.5),
                waitMs(1500),
                mech.shooterOn(),

                // 7. Score Flower 2 element (4th scoring cycle)
                follow(follower, shoot4()),
                mech.waitForShooterReady(0.8),
                waitMs(500),
                mech.flowerUp(),
                mech.startShooting(),
                waitMs(1000),
                mech.stopShooting(),

                // 8. Park
                follow(follower, park())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // Save initial pose immediately so TeleOp handoff works even on an early stop
        AutoMechanisms.cachePose(follower.pose());

        mech = new AutoMechanisms(
                hardwareMap,
                50, 15,            // Shooter kP, kF
                1500, 1600, 2000,  // Shooter, Intake, Transfer velocities (ticks/sec)
                0.025, 0.6, 0.0,   // Flower UP, DOWN, initial positions
                0.52,              // Initial Turret position
                true               // Enable Limelight
        );

        telemetry.setMsTransmissionInterval(100);
        ElapsedTime telemetryTimer = new ElapsedTime();
        Command routine = autoRoutine();

        try {
            mech.waitForStartReady(this, follower);
            if (isStopRequested()) {
                return;
            }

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
