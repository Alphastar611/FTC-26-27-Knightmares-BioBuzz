package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.ivy.Scheduler.schedule;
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
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "ThreeTipUpCoop", group = "Autonomous")
public class ThreeTipUpCoop extends LinearOpMode {

    private final ElapsedTime pathTimer = new ElapsedTime();
    private final ElapsedTime actionTimer = new ElapsedTime();
    private final ElapsedTime shooterSpinTimer = new ElapsedTime();
    private final ElapsedTime scanTimer = new ElapsedTime();

    int shooterVelocity = 1520;
    int intakeVelocity = 1000;
    final int transferVelocity = 2000;
    final double flowerUp = 0.025;
    final double flowerDown = 0.35;

    private Follower follower;
    private DcMotor Shooter;
    private DcMotor Intake;
    private DcMotor Transfer;
    private Servo FlowerMechanism;
    private Limelight3A limelight;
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

    // ===== Helper Commands =====
    private Command followWithTimeout(Path path, double timeoutSec) {
        return sequential(
                instant(pathTimer::reset),
                follow(follower, path).until(() -> pathTimer.seconds() > timeoutSec)
        );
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

    private void transferHoldBack() {
        Transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Transfer.setPower(-0.2);
    }

    private void transferFeed() {
        if (Transfer.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
            Transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        ((DcMotorEx) Transfer).setVelocity(transferVelocity);
    }

    private Command intakeOn() {
        return instant(() -> {
            ((DcMotorEx) Intake).setVelocity(intakeVelocity);
            transferHoldBack();
        });
    }

    private Command flowerDown() {
        return instant(() -> FlowerMechanism.setPosition(flowerDown));
    }

    private Command flowerUp() {
        return instant(() -> FlowerMechanism.setPosition(flowerUp));
    }

    private boolean isGoalUp() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return false;
        }
        return result.getFiducialResults() != null && !result.getFiducialResults().isEmpty();
    }

    private Command executeShotSequence() {
        return sequential(
                instant(shooterSpinTimer::reset),
                waitUntil(() -> (((DcMotorEx) Shooter).getVelocity() > (shooterVelocity - 100)) || shooterSpinTimer.seconds() > 0.8),
                waitMs(200),
                startShooting(),
                waitMs(1500),
                stopShooting()
        );
    }

    // ===== Main Autonomous Routine =====
    public Command autoRoutine() {
        return sequential(
                // 1. Preload - shoot once we reach the end of fire path
                shooterOn(),
                follow(follower, fire()),
                executeShotSequence(),

                // 2. Garden section - intake the whole time (garden → garden_2)
                instant(() -> intakeVelocity = 2400),
                intakeOn(),

                follow(follower, garden()),
                followWithTimeout(collecting(), 1.0),
                followWithTimeout(gardenBuffer(), 1.0),
                followWithTimeout(garden_2(), 1.0),
                waitMs(200),

                // 3. Go to shoot position
                instant(() -> shooterVelocity = 1520),
                shooterOn(),
                instant(() -> FlowerMechanism.setPosition(0.2)),
                follow(follower, shoot()),

                // Wait until the last ~1000ms to shoot
                waitMs(1000),               // <-- shoots in the last second after arriving
                executeShotSequence(),

                // Limelight extra shot check (optional - keep if you still want it)
                instant(scanTimer::reset),
                waitUntil(() -> isGoalUp() || scanTimer.seconds() >= 1.0),
                instant(() -> {
                    shouldExtraShoot = isGoalUp();
                    if (shouldExtraShoot) {
                        actionTimer.reset();
                        startShooting();
                    }
                }),
                waitUntil(() -> !shouldExtraShoot || actionTimer.seconds() >= 1.2),
                instant(() -> {
                    if (shouldExtraShoot) {
                        stopShooting();
                    }
                }),

                // 4. Flower path - flower is already down
                flowerDown(),                       // make sure it is down before starting
                follow(follower, flower()),
                waitMs(200),
                intakeOn(),

                // 5. Collect from flower
                followWithTimeout(collect(), 0.6),
                waitMs(1200),
                shooterOn(),

                // 6. Retract flower while driving to boom
                flowerUp(),                         // <-- retracts on the way to boom
                follow(follower, boom()),
                executeShotSequence(),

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

        // Shooter
        Shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        ((DcMotorEx) Shooter).setVelocityPIDFCoefficients(50, 0, 0, 15);
        Shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Shooter.setDirection(DcMotor.Direction.REVERSE);
        Shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Intake
        Intake.setDirection(DcMotor.Direction.REVERSE);
        Intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        ((DcMotorEx) Intake).setVelocityPIDFCoefficients(30, 0, 0, 16);
        Intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Transfer
        Transfer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        ((DcMotorEx) Transfer).setVelocityPIDFCoefficients(30, 0, 0, 14);
        Transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        turret.setPosition(0.52);
        FlowerMechanism.setPosition(0);

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            Pose current = follower.pose();
            if (!isStopRequested() && (current.x() != 0 || current.y() != 0)) {
                PoseStorage.currentPose = current;
                PoseStorage.hasAutoPose = true;
            }

            LLResult result = limelight.getLatestResult();
            boolean targetVisible = result != null && result.isValid();
            int tagCount = 0;
            if (result != null && result.getFiducialResults() != null) {
                tagCount = result.getFiducialResults().size();
            }

            telemetry.addData("x", current.x());
            telemetry.addData("y", current.y());
            telemetry.addData("heading", current.heading());
            telemetry.addData("Shooter Velocity", ((DcMotorEx) Shooter).getVelocity());
            telemetry.addData("Limelight Valid", targetVisible);
            telemetry.addData("AprilTags Seen", tagCount);
            telemetry.addData("shouldExtraShoot", shouldExtraShoot);

            if (follower.currentPath() != null) {
                telemetry.addData("Distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path index", follower.pathIndex());
            }

            telemetry.update();
        }

        Pose finalPose = follower.pose();
        if (finalPose.x() != 0 || finalPose.y() != 0) {
            PoseStorage.currentPose = finalPose;
            PoseStorage.hasAutoPose = true;
        }
    }
}