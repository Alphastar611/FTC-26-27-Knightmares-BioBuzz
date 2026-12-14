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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Autonomous for when the goal starts tipped DOWN:
 *  1. Spins up the shooter and watches for the goal AprilTag via Limelight (up to 25s).
 *  2. If the goal tips up in time, fires the preloaded element; otherwise skips shooting.
 *  3. Drives to the park zone before the 30s Autonomous period ends.
 */
@Autonomous(name = "GoalDownPark", group = "Goal Down")
public class GoalDownPark extends LinearOpMode {

    private final ElapsedTime autoTimer = new ElapsedTime();
    private boolean tagDetected = false;

    private Follower follower;
    private AutoMechanisms mech;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // --- Field Waypoints (PedroPathing [0..144"] coordinates, degrees) ---
    private final Pose start = poseFactory.of(58.3255, 134.2946, 270);
    private final Pose parkBuffer = poseFactory.of(58.9942, 114.9753, -180);
    private final Pose parkBufferHeading = poseFactory.of(58.9942, 114.9753, 270);
    private final Pose park = poseFactory.of(10.2807, 118.5632, 270);

    // --- Path Definitions ---
    public Path emergencyParkBuffer() {
        return Paths.line(start, parkBuffer).constant(parkBufferHeading);
    }

    public Path park() {
        return Paths.line(parkBuffer, park).constant(park);
    }

    // --- Autonomous Command Sequence ---
    public Command autoRoutine() {
        return sequential(
                instant(() -> {
                    autoTimer.reset();
                    tagDetected = false;
                }),

                // Step 1: Spin up shooter and wait until Limelight sees the goal tag (or 25s timeout)
                mech.shooterOn(),
                mech.flowerTo(0.25),
                waitUntil(() -> {
                    if (mech.isGoalUp()) {
                        tagDetected = true;
                        return true;
                    }
                    return autoTimer.seconds() >= 25.0;
                }),

                // Step 2: Fire preload only if the goal tipped up; otherwise shut shooter down immediately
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

                // Step 3: Drive through buffer waypoint into the park zone
                follow(follower, emergencyParkBuffer()),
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
