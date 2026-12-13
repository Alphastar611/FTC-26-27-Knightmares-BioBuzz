package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Auto.PoseStorage;

public class Localization {

    public static final double DEFAULT_START_X = -7;
    public static final double DEFAULT_START_Y = 70.0;
    public static final double DEFAULT_START_HEADING = -90.0;
    public static final double DEFAULT_START_HEADING_RAD = Math.toRadians(DEFAULT_START_HEADING);
    public static final Pose2D DEFAULT_START_POSE = new Pose2D(
            DistanceUnit.INCH,
            DEFAULT_START_X,
            DEFAULT_START_Y,
            AngleUnit.DEGREES,
            DEFAULT_START_HEADING
    );
    public static final double VEL_SMOOTHING = 0.5;
    // Grace period (ms) so a 1-frame ESD/CRC I2C glitch doesn't jerk the turret
    public static final double FAULT_GRACE_MS = 250.0;

    private static final double DEFAULT_COS_YAW = Math.cos(DEFAULT_START_HEADING_RAD);
    private static final double DEFAULT_SIN_YAW = Math.sin(DEFAULT_START_HEADING_RAD);

    private final RobotHardware Hardware;
    private final ElapsedTime resetTimer = new ElapsedTime();
    private final ElapsedTime healthyTimer = new ElapsedTime();
    private boolean resetPending = false;
    private boolean hasBeenReady = false;

    public double x = DEFAULT_START_X;
    public double y = DEFAULT_START_Y;
    public double yaw = DEFAULT_START_HEADING;
    public double yawRad = DEFAULT_START_HEADING_RAD;
    public double cosYaw = DEFAULT_COS_YAW;
    public double sinYaw = DEFAULT_SIN_YAW;
    public double velX = 0, velY = 0, headingVel = 0;
    public boolean pinpointOK = false;
    public GoBildaPinpointDriver.DeviceStatus status = GoBildaPinpointDriver.DeviceStatus.NOT_READY;

    // Reads whatever position is currently on the Pinpoint (set by RobotHardware init)
    public Localization(RobotHardware hw) {
        this.Hardware = hw;
        if (Hardware.Pinpoint == null) {
            status = GoBildaPinpointDriver.DeviceStatus.NOT_READY;
            return;
        }
        try {
            Hardware.Pinpoint.update();
            status = Hardware.Pinpoint.getDeviceStatus();
            double px = Hardware.Pinpoint.getPosX(DistanceUnit.INCH);
            double py = Hardware.Pinpoint.getPosY(DistanceUnit.INCH);
            double heading = Hardware.Pinpoint.getHeading(AngleUnit.DEGREES);
            if (Double.isFinite(px) && Double.isFinite(py) && Double.isFinite(heading)) {
                this.x = px;
                this.y = py;
                updateHeadingTrig(heading);
                boolean isReady = status == GoBildaPinpointDriver.DeviceStatus.READY;
                if (isReady) {
                    hasBeenReady = true;
                    pinpointOK = true;
                    healthyTimer.reset();
                }
            }
        } catch (Exception ignored) {
        }
    }

    // Manual re-localization trigger (recalibrates IMU and cleanly snaps back to DEFAULT constants)
    public void resetPose() {
        PoseStorage.reset();
        x = DEFAULT_START_X;
        y = DEFAULT_START_Y;
        yaw = DEFAULT_START_HEADING;
        yawRad = DEFAULT_START_HEADING_RAD;
        cosYaw = DEFAULT_COS_YAW;
        sinYaw = DEFAULT_SIN_YAW;
        velX = velY = headingVel = 0;
        if (Hardware.Pinpoint != null) {
            try {
                Hardware.Pinpoint.resetPosAndIMU();
                resetTimer.reset();
                resetPending = true;
            } catch (Exception ignored) {
                pinpointOK = false;
            }
        }
    }

    public boolean isStationary() {
        return Math.abs(velX) <= 1.0 && Math.abs(velY) <= 1.0 && Math.abs(headingVel) <= 5.0;
    }

    public void update() {
        if (Hardware.Pinpoint == null) {
            pinpointOK = false;
            velX = velY = headingVel = 0;
            return;
        }
        try {
            Hardware.Pinpoint.update();
            status = Hardware.Pinpoint.getDeviceStatus();

            if (resetPending) {
                double resetElapsedMs = resetTimer.milliseconds();
                if ((resetElapsedMs >= 300
                        && status != GoBildaPinpointDriver.DeviceStatus.CALIBRATING)
                        || resetElapsedMs >= 800) {
                    Hardware.Pinpoint.setPosition(DEFAULT_START_POSE);
                    healthyTimer.reset();
                    resetPending = false;
                }
                return;
            }

            boolean isReady = status == GoBildaPinpointDriver.DeviceStatus.READY;
            if (isReady) {
                double px = Hardware.Pinpoint.getPosX(DistanceUnit.INCH);
                double py = Hardware.Pinpoint.getPosY(DistanceUnit.INCH);
                double heading = Hardware.Pinpoint.getHeading(AngleUnit.DEGREES);
                double vx = Hardware.Pinpoint.getVelX(DistanceUnit.INCH);
                double vy = Hardware.Pinpoint.getVelY(DistanceUnit.INCH);
                double hv = Hardware.Pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);

                if (Double.isFinite(px) && Double.isFinite(py) && Double.isFinite(heading)) {
                    x = px;
                    y = py;
                    if (heading != yaw) {
                        updateHeadingTrig(heading);
                    }
                    if (Double.isFinite(vx) && Double.isFinite(vy)) {
                        velX += VEL_SMOOTHING * (vx - velX);
                        velY += VEL_SMOOTHING * (vy - velY);
                    }
                    if (Double.isFinite(hv)) {
                        headingVel += VEL_SMOOTHING * (hv - headingVel);
                    }
                    hasBeenReady = true;
                    healthyTimer.reset();
                    pinpointOK = true;
                    return;
                }
            }

            // Tolerate brief 1-frame CRC/ESD reads without twitching; flag persistent faults after 250ms
            pinpointOK = hasBeenReady && (healthyTimer.milliseconds() <= FAULT_GRACE_MS);
            if (!pinpointOK) {
                velX = velY = headingVel = 0;
            }
        } catch (Exception ignored) {
            status = GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ;
            pinpointOK = hasBeenReady && (healthyTimer.milliseconds() <= FAULT_GRACE_MS);
            if (!pinpointOK) {
                velX = velY = headingVel = 0;
            }
        }
    }

    private void updateHeadingTrig(double headingDeg) {
        yaw = headingDeg;
        double rad = Math.toRadians(headingDeg);
        yawRad = rad;
        cosYaw = Math.cos(rad);
        sinYaw = Math.sin(rad);
    }
}
