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
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Auto.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class RobotHardware {

    // Shooter velocity PIDF gains (balanced between Auto's 50/15 and smooth non-overshooting response)
    public static final double SHOOTER_KP = 50.0;
    public static final double SHOOTER_KF = 15.0;

    private static final LynxModule[] EMPTY_HUBS = new LynxModule[0];

    public DcMotor FL, BL, FR, BR;
    public DcMotorEx Shooter, Intake, Transfer;
    public ServoImplEx Turret;
    public Servo FlowerMechanism;
    public GoBildaPinpointDriver Pinpoint;
    public List<LynxModule> hubs;
    private LynxModule[] hubArray = EMPTY_HUBS;

    public int refreshSlot = -1;
    private int nextRefreshSlot = 0;
    private final ElapsedTime refreshTimer = new ElapsedTime();

    public void init(HardwareMap hwMap) {
        init(hwMap, false);
    }

    public void init(HardwareMap hwMap, boolean useAutoPose) {
        Shooter = hwMap.get(DcMotorEx.class, "Shooter");
        Intake = hwMap.get(DcMotorEx.class, "Intake");
        Transfer = hwMap.get(DcMotorEx.class, "Transfer");
        FL = hwMap.get(DcMotor.class, "FL");
        BL = hwMap.get(DcMotor.class, "BL");
        FR = hwMap.get(DcMotor.class, "FR");
        BR = hwMap.get(DcMotor.class, "BR");
        Turret = hwMap.get(ServoImplEx.class, "Turret");
        FlowerMechanism = hwMap.get(Servo.class, "Flower Mechanism");
        Pinpoint = hwMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");

        hubs = hwMap.getAll(LynxModule.class);
        hubArray = hubs.toArray(EMPTY_HUBS);
        for (LynxModule hub : hubArray) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Configure all motors and servos unconditionally so TeleOp still runs in fallback mode
        // even if the Pinpoint I2C cable faults or disconnects between Auto and TeleOp
        setupVelocityMotor(Shooter, DcMotor.Direction.REVERSE, SHOOTER_KP, SHOOTER_KF);
        Intake.setDirection(DcMotor.Direction.REVERSE);
        Intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setupVelocityMotor(Transfer, DcMotor.Direction.FORWARD, 30, 14);

        FR.setDirection(DcMotor.Direction.REVERSE);
        BR.setDirection(DcMotor.Direction.REVERSE);
        FL.setDirection(DcMotor.Direction.FORWARD);
        BL.setDirection(DcMotor.Direction.FORWARD);

        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        Turret.setPwmRange(new PwmControl.PwmRange(500, 2500));
        Turret.setDirection(Servo.Direction.REVERSE);
        FlowerMechanism.setDirection(Servo.Direction.FORWARD);

        if (Pinpoint != null) {
            try {
                Pinpoint.setEncoderResolution(Constants.localizerConfig.podType.get());
                Pinpoint.setEncoderDirections(
                        Constants.localizerConfig.xPodDirection.get(),
                        Constants.localizerConfig.yPodDirection.get());
                Pinpoint.setOffsets(
                        Constants.localizerConfig.xPodOffset.get(),
                        Constants.localizerConfig.yPodOffset.get(),
                        Constants.localizerConfig.offsetUnits.get()
                );

                // Recalibrate Pinpoint IMU gyro zero-offset while stationary to eliminate yaw drift
                Pinpoint.recalibrateIMU();
                ElapsedTime pinpointTimer = new ElapsedTime();
                do {
                    Pinpoint.update();
                } while ((pinpointTimer.milliseconds() < 300
                        || Pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY)
                        && pinpointTimer.milliseconds() < 800);

                // --- POSE HANDOFF & COORDINATE CONVERSION ---
                Pose cachedPose = PoseStorage.currentPose;
                if (useAutoPose
                        && PoseStorage.hasAutoPose
                        && cachedPose != null
                        && Double.isFinite(cachedPose.x())
                        && Double.isFinite(cachedPose.y())
                        && Double.isFinite(cachedPose.heading())) {
                    double autoX = cachedPose.x();
                    double autoY = cachedPose.y();
                    double autoHeadingDeg = Math.toDegrees(cachedPose.heading());

                    // Convert Auto frame [0, 144] to Tele-Op frame [-72, 72]
                    double teleX = autoY - 72.0;
                    double teleY = (72.0 - autoX) + 4;
                    double teleHeading = AngleUnit.normalizeDegrees(autoHeadingDeg - 90.0);

                    Pinpoint.setPosition(new Pose2D(
                            DistanceUnit.INCH,
                            teleX,
                            teleY,
                            AngleUnit.DEGREES,
                            teleHeading
                    ));
                    Pinpoint.update();
                } else if (useAutoPose) {
                    // Standalone TeleOp start (or invalid cached pose): explicitly apply default starting pose
                    Pinpoint.setPosition(Localization.DEFAULT_START_POSE);
                    Pinpoint.update();
                }
            } catch (Exception ignored) {
            }
        }

        refreshTimer.reset();
    }

    private void setupVelocityMotor(DcMotorEx motor, DcMotor.Direction dir, double p, double f) {
        motor.setDirection(dir);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setVelocityPIDFCoefficients(p, 0, 0, f);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void beginLoop() {
        for (LynxModule hub : hubArray) {
            hub.clearBulkCache();
        }
        refreshSlot = -1;
        if (refreshTimer.milliseconds() >= 30) {
            nextRefreshSlot = (nextRefreshSlot + 1) % 9;
            refreshSlot = nextRefreshSlot;
            refreshTimer.reset();
        }
    }

    public boolean needsWrite(double current, double last, double eps, int slot) {
        if (refreshSlot == slot || Double.isNaN(last)) return true;
        if (current == 0) return last != 0;
        return Math.abs(current - last) > eps;
    }

    /** Safely halts all motors on OpMode termination, bypassing SDK lastKnownPower cache staleness. */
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