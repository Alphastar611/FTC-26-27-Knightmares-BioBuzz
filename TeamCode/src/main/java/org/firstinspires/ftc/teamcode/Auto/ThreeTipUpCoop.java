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

@Autonomous(name = "ThreeTipUpCoop", group = "Autonomous")
public class ThreeTipUpCoop extends LinearOpMode {

    private final ElapsedTime scanTimer = new ElapsedTime();

    private Follower follower;
    private AutoMechanisms mech;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private boolean shouldExtraShoot = false;

    // ===== Poses =====
    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose fire = poseFactory.of(34, 12, 65);
    private final Pose gardenStart = poseFactory.of(34, 12, 65);
    private final Pose garden = poseFactory.of(9.4024, 10.9121, 270);
    private final Pose gardenControl1 = poseFactory.of(8.8943, 24.3024, 0);
    private final Pose collecting = poseFactory.of(9.2288, 5.8473, -91.9622);
    private final Pose gardenBufferStart = poseFactory.of(9.2288, 5.8473, 270);
    private final Pose gardenBuffer = poseFactory.of(9.3812, 21.0733, 270);
    private final Pose garden_2Start = poseFactory.of(9.3812, 21.0733, 270);
    private final Pose garden_2 = poseFactory.of(9.6563, 4.9638, 270);
    private final Pose shootStart = poseFactory.of(9.6563, 4.9638, 270);
    private final Pose shoot = poseFactory.of(34, 12, 65);
    private final Pose shootControl1 = poseFactory.of(43.3151, 15.5632, 0);
    private final Pose flowerStart = poseFactory.of(34, 12, 65);
    private final Pose flower = poseFactory.of(24, 50, 180);
    private final Pose flowerControl1 = poseFactory.of(34.6286, 49.6288, 0);
    private final Pose collectStart = poseFactory.of(24, 50, 180);
    private final Pose collect = poseFactory.of(8, 50, 180);
    private final Pose boomStart = poseFactory.of(8, 50, 180);
    private final Pose boom = poseFactory.of(34, 12, 65);
    private final Pose boomControl1 = poseFactory.of(38.4023, 52.4943, 0);
    private final Pose park = poseFactory.of(14.298, 95.3352, 90.7328);
    private final Pose parkControl1 = poseFactory.of(14.632, 69.2167, 0);

    // ===== Paths =====
    public Path fire() {
        return Paths.line(start, fire).linear(start, fire);
    }

    public Path garden() {
        return Paths.curve(gardenStart, gardenControl1, garden).linear(gardenStart, garden);
    }

    public Path collecting() {
        return Paths.line(garden, collecting).tangent();
    }

    public Path gardenBuffer() {
        return Paths.line(gardenBufferStart, gardenBuffer).linear(gardenBufferStart, gardenBuffer);
    }

    public Path garden_2() {
        return Paths.line(garden_2Start, garden_2).linear(garden_2Start, garden_2);
    }

    public Path shoot() {
        return Paths.curve(shootStart, shootControl1, shoot).linear(shootStart, shoot);
    }

    public Path flower() {
        return Paths.curve(flowerStart, flowerControl1, flower).linear(flowerStart, flower);
    }

    public Path collect() {
        return Paths.line(collectStart, collect).linear(collectStart, collect);
    }

    public Path boom() {
        return Paths.curve(boomStart, boomControl1, boom).linear(boomStart, boom);
    }

    public Path park() {
        return Paths.curve(boom, parkControl1, park).tangent();
    }

    // ===== Main Autonomous Routine =====
    public Command autoRoutine() {
        return sequential(
                // 1. Preload - shoot once we reach the end of fire path
                mech.shooterOn(),
                follow(follower, fire()),
                mech.executeShotSequence(),

                // 2. Garden section - intake the whole time (garden -> garden_2)
                instant(() -> mech.intakeVelocity = 2400),
                mech.intakeOn(),

                follow(follower, garden()),
                mech.followWithTimeout(follower, collecting(), 1.0),
                mech.followWithTimeout(follower, gardenBuffer(), 1.0),
                mech.followWithTimeout(follower, garden_2(), 1.0),
                waitMs(200),

                // 3. Go to shoot position
                instant(() -> mech.shooterVelocity = 1520),
                mech.shooterOn(),
                mech.flowerTo(0.2),
                follow(follower, shoot()),

                // Wait ~1000ms after arriving before shooting
                waitMs(1000),
                mech.executeShotSequence(),

                // Limelight extra shot check (latches detection inside waitUntil to avoid 1-frame flicker misses)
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
                conditional(
                        () -> shouldExtraShoot,
                        sequential(
                                mech.shooterOn(),
                                mech.waitForShooterReady(0.8),
                                mech.startShooting(),
                                waitMs(1200),
                                mech.stopShooting()
                        ),
                        Command.NOOP
                ),

                // 4. Flower path
                mech.flowerDown(),
                follow(follower, flower()),
                waitMs(200),
                mech.intakeOn(),

                // 5. Collect from flower
                mech.followWithTimeout(follower, collect(), 0.6),
                waitMs(1200),
                mech.shooterOn(),

                // 6. Retract flower while driving to boom
                mech.flowerUp(),
                follow(follower, boom()),
                mech.executeShotSequence(),

                // 7. Park
                follow(follower, park())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        AutoMechanisms.cachePose(follower.pose());

        mech = new AutoMechanisms(
                hardwareMap,
                50, 15,
                1520, 1000, 2000,
                0.025, 0.35, 0.0,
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
                if (!isStopRequested()) {
                    AutoMechanisms.cachePose(current);
                }

                if (telemetryTimer.milliseconds() >= 150) {
                    int tagCount = mech.getValidTagCount();

                    if (current != null) {
                        telemetry.addData("x", current.x());
                        telemetry.addData("y", current.y());
                        telemetry.addData("heading (deg)", Math.toDegrees(current.heading()));
                    }
                    telemetry.addData("Shooter Velocity", mech.getShooterVelocity());
                    telemetry.addData("Limelight Valid", tagCount > 0);
                    telemetry.addData("AprilTags Seen", tagCount);
                    telemetry.addData("shouldExtraShoot", shouldExtraShoot);

                    if (follower.currentPath() != null) {
                        telemetry.addData("Distance remaining", follower.distanceToEndpoint());
                        telemetry.addData("Path index", follower.pathIndex());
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
