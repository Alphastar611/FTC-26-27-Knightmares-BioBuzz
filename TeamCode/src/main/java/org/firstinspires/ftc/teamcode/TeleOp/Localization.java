package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Auto.PoseStorage;

/**
 * Tracks the robot's field position (X, Y in inches) and heading (Yaw in degrees)
 * during TeleOp using the GoBilda Pinpoint odometry computer.
 * <p>
 * TeleOp Field Coordinate Frame: origin (0, 0) is the center of the 144" x 144" field
 * (axes span -72" to +72"), with a default standalone start pose of (-7.0", 70.0") at -90.0°.
 */
public class Localization {

    // Default starting pose when TeleOp is run standalone (without a saved Autonomous pose)
    public static final double DEFAULT_START_X = -7.0;
    public static final double DEFAULT_START_Y = 70.0;
    public static final double DEFAULT_START_HEADING = -90.0;
    public static final Pose2D DEFAULT_START_POSE = new Pose2D(
            DistanceUnit.INCH,
            DEFAULT_START_X,
            DEFAULT_START_Y,
            AngleUnit.DEGREES,
            DEFAULT_START_HEADING
    );

    // Ignore brief 1-frame static/I2C read glitches for up to 250ms before entering fallback mode
    public static final double FAULT_GRACE_MS = 250.0;

    private final RobotHardware hardware;
    private final ElapsedTime resetTimer = new ElapsedTime();
    private final ElapsedTime healthyTimer = new ElapsedTime();
    private boolean resetPending = false;
    private boolean hasBeenReady = false;

    // Current robot pose (inches and degrees)
    public double x = DEFAULT_START_X;
    public double y = DEFAULT_START_Y;
    public double yaw = DEFAULT_START_HEADING;

    // Smoothed robot velocities (inches/sec and degrees/sec)
    public double velX = 0.0;
    public double velY = 0.0;
    public double headingVel = 0.0;

    // Health status used by TurretShooter to switch to fixed fallback shooting if Pinpoint faults
    public boolean pinpointOK = false;
    public GoBildaPinpointDriver.DeviceStatus status = GoBildaPinpointDriver.DeviceStatus.NOT_READY;

    /** Reads the initial pose loaded onto the Pinpoint during RobotHardware.init(). */
    public Localization(RobotHardware hw) {
        this.hardware = hw;
        if (hardware.Pinpoint == null) {
            status = GoBildaPinpointDriver.DeviceStatus.NOT_READY;
            return;
        }

        try {
            hardware.Pinpoint.update();
            status = hardware.Pinpoint.getDeviceStatus();

            double px = hardware.Pinpoint.getPosX(DistanceUnit.INCH);
            double py = hardware.Pinpoint.getPosY(DistanceUnit.INCH);
            double heading = hardware.Pinpoint.getHeading(AngleUnit.DEGREES);

            if (Double.isFinite(px) && Double.isFinite(py) && Double.isFinite(heading)) {
                this.x = px;
                this.y = py;
                this.yaw = heading;

                if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
                    hasBeenReady = true;
                    pinpointOK = true;
                    healthyTimer.reset();
                }
            }
        } catch (Exception ignored) {
        }
    }

    /**
     * Resets robot pose back to DEFAULT_START_POSE and recalibrates the Pinpoint IMU gyro.
     * Runs non-blocking across subsequent update() loops so driving never freezes mid-match.
     */
    public void resetPose() {
        PoseStorage.reset();
        x = DEFAULT_START_X;
        y = DEFAULT_START_Y;
        yaw = DEFAULT_START_HEADING;
        clearVelocities();

        if (hardware.Pinpoint != null) {
            try {
                hardware.Pinpoint.resetPosAndIMU();
                resetTimer.reset();
                resetPending = true;
            } catch (Exception ignored) {
                pinpointOK = false;
            }
        }
    }

    /**
     * Returns true when the robot is practically still, ensuring the driver doesn't
     * recalibrate the gyro while the robot is moving (which would cause gyro drift).
     */
    public boolean isStationary() {
        return Math.abs(velX) <= 1.0
                && Math.abs(velY) <= 1.0
                && Math.abs(headingVel) <= 5.0;
    }

    /** Polls the Pinpoint once per loop to update robot position, heading, and velocity. */
    public void update() {
        if (hardware.Pinpoint == null) {
            pinpointOK = false;
            clearVelocities();
            return;
        }

        try {
            hardware.Pinpoint.update();
            status = hardware.Pinpoint.getDeviceStatus();

            // Wait for non-blocking IMU recalibration to finish before applying DEFAULT_START_POSE
            if (resetPending) {
                double elapsedMs = resetTimer.milliseconds();
                boolean finishedCalibrating = elapsedMs >= 300
                        && status != GoBildaPinpointDriver.DeviceStatus.CALIBRATING;
                if (finishedCalibrating || elapsedMs >= 800) {
                    hardware.Pinpoint.setPosition(DEFAULT_START_POSE);
                    healthyTimer.reset();
                    resetPending = false;
                }
                return;
            }

            // Normal reading when Pinpoint reports READY
            if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
                double px = hardware.Pinpoint.getPosX(DistanceUnit.INCH);
                double py = hardware.Pinpoint.getPosY(DistanceUnit.INCH);
                double heading = hardware.Pinpoint.getHeading(AngleUnit.DEGREES);
                double vx = hardware.Pinpoint.getVelX(DistanceUnit.INCH);
                double vy = hardware.Pinpoint.getVelY(DistanceUnit.INCH);
                double hv = hardware.Pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);

                if (Double.isFinite(px) && Double.isFinite(py) && Double.isFinite(heading)) {
                    x = px;
                    y = py;
                    yaw = heading;

                    // Average new velocity 50/50 with previous reading to smooth out encoder noise
                    if (Double.isFinite(vx) && Double.isFinite(vy)) {
                        velX = 0.5 * (velX + vx);
                        velY = 0.5 * (velY + vy);
                    }
                    if (Double.isFinite(hv)) {
                        headingVel = 0.5 * (headingVel + hv);
                    }

                    hasBeenReady = true;
                    healthyTimer.reset();
                    pinpointOK = true;
                    return;
                }
            }

            handleUnhealthyRead();
        } catch (Exception ignored) {
            status = GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ;
            handleUnhealthyRead();
        }
    }

    /** Keeps the last good pose during brief (<250ms) glitches; flags a real fault if it persists. */
    private void handleUnhealthyRead() {
        pinpointOK = hasBeenReady && (healthyTimer.milliseconds() <= FAULT_GRACE_MS);
        if (!pinpointOK) {
            clearVelocities();
        }
    }

    private void clearVelocities() {
        velX = 0.0;
        velY = 0.0;
        headingVel = 0.0;
    }
}
