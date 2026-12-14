package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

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

/**
 * Partner-coordinated Autonomous for when the goal starts tipped DOWN:
 *  - Waits for the alliance partner to tip the goal up (Limelight AprilTag visible, up to 25s).
 *  - If tipped up: shoots preload, collects from the flower, shoots a 2nd element, waits at a
 *    clear staging pose until 25s so the partner has room to work, then returns to park.
 *  - If never tipped up by 25s: shuts off the shooter and runs the emergency park path.
 */
@Autonomous(name = "GoalDownPartner", group = "Goal Down")
public class GoalDownPartner extends LinearOpMode {

    private final ElapsedTime autoTimer = new ElapsedTime();
    private boolean tagDetected = false;

    private Follower follower;
    private AutoMechanisms mech;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // --- Field Waypoints (PedroPathing [0..144"] coordinates, degrees) ---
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

    // --- Path Definitions ---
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

    // --- Autonomous Command Sequence ---
    public Command autoRoutine() {
        // Branch A: Goal tipped up -> score preload, cycle flower, wait out traffic until 25s, park
        Command normalBranch = sequential(
                // 1. Score preload
                waitMs(500),
                mech.flowerUp(),
                mech.startShooting(),
                waitMs(1500),
                mech.stopShooting(),

                // 2. Collect from flower
                follow(follower, flowerBuffer()),
                mech.flowerDown(),
                mech.intakeOn(),
                waitMs(250),
                mech.followWithTimeout(follower, flowerCollect(), 0.5),
                waitMs(1000),

                // 3. Drive back and score 2nd element
                mech.shooterOn(),
                follow(follower, shoot2Buffer()),
                follow(follower, shoot2()),
                mech.waitForShooterReady(0.8),
                mech.startShooting(),
                waitMs(1500),
                mech.flowerUp(),
                mech.stopShooting(),

                // 4. Move out of partner's lanes until 25s, then park
                follow(follower, waitingPath()),
                waitUntil(() -> autoTimer.seconds() >= 25.0),

                follow(follower, returnPose()),
                follow(follower, park())
        );

        // Branch B: Goal stayed down through 25s -> stop shooter and park immediately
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

                // Spin up shooter and watch Limelight until goal tag appears or 25s elapses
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
                100, 15,            // Shooter kP, kF
                1460, 2400, 2800,   // Shooter, Intake, Transfer velocities (ticks/sec)
                0.025, 0.35, 0.025, // Flower UP, DOWN, initial positions
                0.52,               // Initial Turret position
                true                // Enable Limelight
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
                    telemetry.addData("Auto Timer", "%.1fs", autoTimer.seconds());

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
