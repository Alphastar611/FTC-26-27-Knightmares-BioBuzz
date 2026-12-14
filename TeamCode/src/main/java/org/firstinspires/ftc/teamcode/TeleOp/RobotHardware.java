package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Auto.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Central hardware configuration for TeleOp.
 * <p>
 * Maps motors, servos, REV Hubs, and the GoBilda Pinpoint odometry computer,
 * enables manual REV Hub bulk sensor caching, converts any saved Autonomous end
 * pose into TeleOp's centered field coordinates, and safely stops all motors on exit.
 */
public class RobotHardware {

    // Shooter velocity PIDF gains (tuned for fast spin-up without velocity overshoot)
    public static final double SHOOTER_KP = 50.0;
    public static final double SHOOTER_KF = 15.0;

    // Transfer velocity PIDF gains
    public static final double TRANSFER_KP = 30.0;
    public static final double TRANSFER_KF = 14.0;

    // Drivetrain motors
    public DcMotor FL, BL, FR, BR;

    // Mechanism motors
    public DcMotorEx Shooter, Intake, Transfer;

    // Mechanism servos
    public ServoImplEx Turret;
    public Servo FlowerMechanism;

    // Odometry computer (may be null if unplugged; TeleOp falls back gracefully)
    public GoBildaPinpointDriver Pinpoint;

    // Control Hub + Expansion Hub list for manual bulk sensor reads
    public List<LynxModule> hubs = Collections.emptyList();

    public void init(HardwareMap hwMap) {
        init(hwMap, false);
    }

    /**
     * Initializes all hardware devices.
     *
     * @param hwMap       FTC HardwareMap from the active OpMode
     * @param useAutoPose If true, loads the saved Autonomous end pose (or default start pose)
     */
    public void init(HardwareMap hwMap, boolean useAutoPose) {
        // 1. Look up motors, servos, and sensors from the Robot Configuration
        Shooter = hwMap.get(DcMotorEx.class, "Shooter");
        Intake = hwMap.get(DcMotorEx.class, "Intake");
        Transfer = hwMap.get(DcMotorEx.class, "Transfer");

        FL = hwMap.get(DcMotor.class, "FL");
        BL = hwMap.get(DcMotor.class, "BL");
        FR = hwMap.get(DcMotor.class, "FR");
        BR = hwMap.get(DcMotor.class, "BR");

        Turret = hwMap.get(ServoImplEx.class, "Turret");
        FlowerMechanism = hwMap.get(Servo.class, "Flower Mechanism");

        // Use tryGet so an unplugged or faulted Pinpoint cable doesn't crash TeleOp
        Pinpoint = hwMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");

        // 2. Enable MANUAL bulk caching so all encoder/current reads share one USB/UART packet per loop
        hubs = hwMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // 3. Configure mechanism motors
        setupVelocityMotor(Shooter, DcMotor.Direction.REVERSE, SHOOTER_KP, SHOOTER_KF);

        Intake.setDirection(DcMotor.Direction.REVERSE);
        Intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        setupVelocityMotor(Transfer, DcMotor.Direction.FORWARD, TRANSFER_KP, TRANSFER_KF);

        // 4. Configure drivetrain motors (Note: gamepad stick Y is negative when pushed forward)
        FR.setDirection(DcMotor.Direction.REVERSE);
        BR.setDirection(DcMotor.Direction.REVERSE);
        FL.setDirection(DcMotor.Direction.FORWARD);
        BL.setDirection(DcMotor.Direction.FORWARD);

        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // 5. Configure servos (extended 500-2500 us PWM range gives the turret its 355° travel)
        Turret.setPwmRange(new PwmControl.PwmRange(500, 2500));
        Turret.setDirection(Servo.Direction.REVERSE);
        FlowerMechanism.setDirection(Servo.Direction.FORWARD);

        // 6. Configure Pinpoint odometry & load starting field position
        initPinpoint(useAutoPose);
    }

    /** Configures the Pinpoint odometry pods, recalibrates the IMU, and sets the initial pose. */
    private void initPinpoint(boolean useAutoPose) {
        if (Pinpoint == null) {
            return;
        }

        try {
            // Apply the same pod resolution, directions, and offsets tuned in Pedro Constants
            Pinpoint.setEncoderResolution(Constants.localizerConfig.podType.get());
            Pinpoint.setEncoderDirections(
                    Constants.localizerConfig.xPodDirection.get(),
                    Constants.localizerConfig.yPodDirection.get()
            );
            Pinpoint.setOffsets(
                    Constants.localizerConfig.xPodOffset.get(),
                    Constants.localizerConfig.yPodOffset.get(),
                    Constants.localizerConfig.offsetUnits.get()
            );

            // Recalibrate the gyro while stationary during INIT (wait at least 300ms, up to 800ms max)
            Pinpoint.recalibrateIMU();
            ElapsedTime calibrateTimer = new ElapsedTime();
            Pinpoint.update();
            while ((calibrateTimer.milliseconds() < 300
                    || Pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY)
                    && calibrateTimer.milliseconds() < 800) {
                Pinpoint.update();
            }

            if (!useAutoPose) {
                return;
            }

            // Load the ending pose saved by Autonomous, or fall back to the default start pose.
            // PedroPathing Auto uses a [0, 144] inch corner-origin field frame, whereas TeleOp
            // uses a [-72, +72] inch center-origin field frame rotated by 90 degrees.
            Pose cachedPose = PoseStorage.currentPose;
            if (PoseStorage.hasAutoPose && isValidPose(cachedPose)) {
                double autoX = cachedPose.x();
                double autoY = cachedPose.y();
                double autoHeadingDeg = Math.toDegrees(cachedPose.heading());

                double teleX = autoY - 72.0;
                double teleY = (72.0 - autoX) + 4.0;
                double teleHeading = AngleUnit.normalizeDegrees(autoHeadingDeg - 90.0);

                Pinpoint.setPosition(new Pose2D(
                        DistanceUnit.INCH,
                        teleX,
                        teleY,
                        AngleUnit.DEGREES,
                        teleHeading
                ));
                Pinpoint.update();
            } else {
                Pinpoint.setPosition(Localization.DEFAULT_START_POSE);
                Pinpoint.update();
            }
        } catch (Exception ignored) {
            // If I2C communication fails during init, Localization will detect the fault and
            // TeleOp will automatically run in safe fallback mode.
        }
    }

    private static boolean isValidPose(Pose pose) {
        return pose != null
                && Double.isFinite(pose.x())
                && Double.isFinite(pose.y())
                && Double.isFinite(pose.heading());
    }

    private void setupVelocityMotor(DcMotorEx motor, DcMotor.Direction dir, double kP, double kF) {
        motor.setDirection(dir);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setVelocityPIDFCoefficients(kP, 0.0, 0.0, kF);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /** Clears each REV Hub's sensor cache at the start of every TeleOp loop iteration. */
    public void beginLoop() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    /**
     * Returns true when a motor/servo command has changed enough to send a new write to the Hub.
     * Skipping unchanged commands reduces USB/RS-485 bus traffic and keeps loop times fast.
     */
    public boolean hasChanged(double currentValue, double lastValue, double tolerance) {
        if (Double.isNaN(lastValue)) {
            return true;
        }
        // Always send exact zero immediately so motors never creep when stopping
        if (currentValue == 0.0) {
            return lastValue != 0.0;
        }
        return Math.abs(currentValue - lastValue) > tolerance;
    }

    /**
     * Safely stops all motors when the OpMode stops.
     * Note: Motors running in velocity PID mode must be stopped with setVelocity(0.0) first,
     * because the FTC SDK's internal power cache can otherwise ignore a bare setPower(0.0).
     */
    public void stopAll() {
        try {
            Shooter.setVelocity(0.0);
            Shooter.setPower(0.0);
            Intake.setPower(0.0);
            if (Transfer.getMode().isPIDMode()) {
                Transfer.setVelocity(0.0);
            }
            Transfer.setPower(0.0);
            FL.setPower(0.0);
            BL.setPower(0.0);
            FR.setPower(0.0);
            BR.setPower(0.0);
        } catch (Exception ignored) {
        }
    }
}
