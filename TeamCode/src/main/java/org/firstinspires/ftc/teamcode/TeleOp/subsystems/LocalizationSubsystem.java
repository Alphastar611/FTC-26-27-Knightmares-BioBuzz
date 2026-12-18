package org.firstinspires.ftc.teamcode.TeleOp.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.TeleOp.hardware.TeleOpHardware;

/**
 * Odometry and goal-targeting geometry subsystem backed by the GoBilda Pinpoint computer.
 * <p>
 * Polls the Pinpoint once per control loop, filters out transient single-frame I2C glitches,
 * and precomputes the field vector and bearing angle to the active goal.
 */
public class LocalizationSubsystem {

    // Manual pose reset location triggered by Driver 1's Back button
    public static final double RESET_X_IN = -11.0;
    public static final double RESET_Y_IN = 64.5;
    public static final double RESET_HEADING_DEG = -90.0;
    private static final Pose2D RESET_POSE = new Pose2D(
            DistanceUnit.INCH,
            RESET_X_IN,
            RESET_Y_IN,
            AngleUnit.DEGREES,
            RESET_HEADING_DEG
    );

    // Field goal coordinates (inches)
    public static final double GOAL_X_POS = 12.0;
    public static final double GOAL_X_NEG = -12.0;
    public static final double GOAL_Y = 12.0;

    // Pod mounting offsets from robot center (inches)
    private static final double X_POD_OFFSET_IN = 0.0;
    private static final double Y_POD_OFFSET_IN = -5.0;

    // Tolerate brief 1-frame static/CRC I2C read glitches for up to 250ms
    private static final double FAULT_GRACE_MS = 250.0;

    private final GoBildaPinpointDriver pinpoint;
    private final ElapsedTime healthyTimer = new ElapsedTime();
    private boolean hasBeenReady = false;
    private boolean healthy = false;
    private GoBildaPinpointDriver.DeviceStatus deviceStatus =
            GoBildaPinpointDriver.DeviceStatus.NOT_READY;

    private double robotX = 0.0;
    private double robotY = 0.0;
    private double robotYawDeg = 0.0;
    private double robotTotalYawDeg = 0.0;

    private double goalX = GOAL_X_NEG;
    private double angleToGoalDeg = 0.0;

    public LocalizationSubsystem(TeleOpHardware hardware) {
        this.pinpoint = hardware.pinpoint;
        if (pinpoint == null) {
            return;
        }

        try {
            // Configure Pinpoint pod geometry before resetting pose and calibrating IMU
            pinpoint.setEncoderDirections(
                    GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.REVERSED
            );
            pinpoint.setOffsets(X_POD_OFFSET_IN, Y_POD_OFFSET_IN, DistanceUnit.INCH);
            pinpoint.setEncoderResolution(
                    GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
            );
            pinpoint.resetPosAndIMU();

            // Wait while stationary during INIT (300ms min, 800ms max) so IMU zeroing completes
            ElapsedTime calibrationTimer = new ElapsedTime();
            do {
                pinpoint.update();
            } while ((calibrationTimer.milliseconds() < 300.0
                    || pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY)
                    && calibrationTimer.milliseconds() < 800.0);

            update();
        } catch (Exception ignored) {
            healthy = false;
        }
    }

    /** Polls Pinpoint once per loop and refreshes cached pose and goal-bearing calculations. */
    public void update() {
        if (pinpoint == null) {
            healthy = false;
            return;
        }

        try {
            pinpoint.update();
            deviceStatus = pinpoint.getDeviceStatus();

            boolean isReady = (deviceStatus == GoBildaPinpointDriver.DeviceStatus.READY);
            if (isReady) {
                double x = pinpoint.getPosX(DistanceUnit.INCH);
                double y = pinpoint.getPosY(DistanceUnit.INCH);
                double yaw = pinpoint.getHeading(AngleUnit.DEGREES);
                double totalYaw = pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);

                if (Double.isFinite(x) && Double.isFinite(y)
                        && Double.isFinite(yaw) && Double.isFinite(totalYaw)) {
                    robotX = x;
                    robotY = y;
                    robotYawDeg = yaw;
                    robotTotalYawDeg = totalYaw;
                    recomputeGoalGeometry();

                    hasBeenReady = true;
                    healthyTimer.reset();
                    healthy = true;
                    return;
                }
            }

            healthy = hasBeenReady && (healthyTimer.milliseconds() <= FAULT_GRACE_MS);
        } catch (Exception ignored) {
            deviceStatus = GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ;
            healthy = hasBeenReady && (healthyTimer.milliseconds() <= FAULT_GRACE_MS);
        }
    }

    /** Snaps the Pinpoint odometry position to (-11.0", 64.5") at -90.0 degrees. */
    public void resetFieldPose() {
        robotX = RESET_X_IN;
        robotY = RESET_Y_IN;
        robotYawDeg = RESET_HEADING_DEG;
        recomputeGoalGeometry();

        if (pinpoint != null) {
            try {
                pinpoint.setPosition(RESET_POSE);
                pinpoint.update();
                robotTotalYawDeg = pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);
                healthyTimer.reset();
            } catch (Exception ignored) {
                healthy = false;
            }
        }
    }

    /** Ivy instant command: resets robot field coordinates to the reference wall pose. */
    public Command resetPoseCommand() {
        return instant(this::resetFieldPose);
    }

    private void recomputeGoalGeometry() {
        goalX = (robotX > 0.0) ? GOAL_X_POS : GOAL_X_NEG;
        double deltaX = goalX - robotX;
        double deltaY = GOAL_Y - robotY;
        angleToGoalDeg = Math.toDegrees(Math.atan2(deltaY, deltaX));
    }

    public double getX() {
        return robotX;
    }

    public double getY() {
        return robotY;
    }

    public double getYawDeg() {
        return robotYawDeg;
    }

    public double getTotalYawDeg() {
        return robotTotalYawDeg;
    }

    public double getGoalX() {
        return goalX;
    }

    public double getAngleToGoalDeg() {
        return angleToGoalDeg;
    }

    public boolean isHealthy() {
        return healthy;
    }

    public GoBildaPinpointDriver.DeviceStatus getDeviceStatus() {
        return deviceStatus;
    }
}
