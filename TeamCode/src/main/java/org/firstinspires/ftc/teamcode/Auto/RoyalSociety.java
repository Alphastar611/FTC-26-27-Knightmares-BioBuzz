package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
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
 * Alliance-clearance Autonomous ("RoyalSociety"):
 *  1. Curves out of the alliance partner's path to a midfield waiting pose and waits 7.5s.
 *  2. Spins up the shooter, drives to the shooting spot, waits 5.0s, and fires the preload.
 *  3. Drives to the park position.
 */
@Autonomous(name = "RoyalSociety", group = "Royal Society")
public class RoyalSociety extends LinearOpMode {

    private Follower follower;
    private AutoMechanisms mech;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // --- Field Waypoints (PedroPathing [0..144"] coordinates, degrees) ---
    private final Pose start = poseFactory.of(60.2933, 134.6523, 90);
    private final Pose idle = poseFactory.of(34.1757, 58.6448, 270);
    private final Pose idleControl1 = poseFactory.of(65.0732, 112.7666, 0);
    private final Pose idleControl2 = poseFactory.of(24.0601, 138.9629, 0);
    private final Pose shootStart = poseFactory.of(34.1757, 58.6448, 270);
    private final Pose shoot = poseFactory.of(33.9488, 12.1605, 60);
    private final Pose park = poseFactory.of(12.5409, 92.8462, 90);

    // --- Path Definitions ---
    public Path halt() {
        return Paths.curve(start, idleControl1, idleControl2, idle).constant(idle);
    }

    public Path shoot() {
        return Paths.line(shootStart, shoot).linear(shootStart, shoot);
    }

    public Path park() {
        return Paths.line(shoot, park).constant(park);
    }

    // --- Autonomous Command Sequence ---
    public Command autoRoutine() {
        return sequential(
                // Step 1: Move out of the alliance partner's lane and wait for clearance
                follow(follower, halt()),
                waitMs(7500),
                mech.shooterOn(),

                // Step 2: Drive to shooting position and score the preloaded element
                follow(follower, shoot()),
                waitMs(5000),
                mech.startShooting(),
                waitMs(1500),
                mech.stopShooting(),

                // Step 3: Park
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
                1520, 2000, 2800,  // Shooter, Intake, Transfer velocities (ticks/sec)
                0.025, 0.35, 0.0,  // Flower UP, DOWN, initial positions
                0.507,             // Initial Turret position
                false              // Limelight not required for this routine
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
