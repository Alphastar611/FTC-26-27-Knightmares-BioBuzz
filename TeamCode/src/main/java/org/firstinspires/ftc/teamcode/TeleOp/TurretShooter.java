package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Automatic turret aiming and distance-based shooter velocity controller for TeleOp.
 * <p>
 * Uses the robot's field pose from Localization to aim the 355-degree turret servo at the
 * active goal and set flywheel speed from a tuned cubic distance curve. Automatically
 * falls back to centered turret + fixed 1500 ticks/sec shooting if Pinpoint odometry faults.
 */
public class TurretShooter {

    // Cubic distance-to-velocity curve coefficients: velocity(d) = A*d^3 + B*d^2 + C*d + D
    public static final double SHOOTER_A = -0.00595183;
    public static final double SHOOTER_B = 1.01756;
    public static final double SHOOTER_C = -50.807;
    public static final double SHOOTER_D = 2140.21;

    // Shooter velocity limits & trims (encoder ticks/sec)
    public static final double POS_SIDE_VEL_TRIM = 120.0;
    public static final double MAX_SHOOTER_VEL = 1700.0;
    public static final double FALLBACK_SHOOTER_VEL = 1500.0;

    // Maximum rate of change for flywheel speed (ticks/sec^2) to prevent current spikes
    public static final double MAX_ACCEL_PER_SEC = 3000.0;

    // Field & goal coordinates in TeleOp's centered [-72", +72"] frame
    public static final double BASE_GOAL_X_NEG = -10.0;
    public static final double BASE_GOAL_X_POS = 10.0;
    public static final double BASE_GOAL_Y = 16.5;
    public static final double MAX_SIDE_SHIFT = 6.0;
    public static final double MAX_X_SIDE_SHIFT = 4.0;
    public static final double FIELD_HALF_WIDTH = 72.0;

    // Turret mounting offset & servo travel constants
    public static final double TURRET_OFFSET_FORWARD = -2.0;
    public static final double SERVO_MAX_RANGE = 355.0;
    public static final double TURRET_CENTER_POS = 0.52;
    public static final double POS_SIDE_HEADING_TRIM = -3.0;

    // Distance from the goal Y coordinate to the +72" and -72" side walls
    private static final double POS_MAX_WALL_DIST = FIELD_HALF_WIDTH - BASE_GOAL_Y;
    private static final double NEG_MAX_WALL_DIST = FIELD_HALF_WIDTH + BASE_GOAL_Y;

    // Midpoint (357.5°) of the 5° unreachable gap (355°.360°), used to pick the closer end-stop
    private static final double DEAD_ZONE_MIDPOINT_DEG = (SERVO_MAX_RANGE + 360.0) / 2.0;

    private final RobotHardware hw;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private boolean loopTimerStarted = false;

    // Driver/Operator toggles and live trims
    public boolean turretOn = true;
    public boolean shooterOn = true;
    public boolean turretInRange = true;
    public int headingOffset = 0;
    public int velocityOffset = 0;

    // Telemetry-visible aiming & velocity state
    public double goalX = BASE_GOAL_X_NEG;
    public double goalY = BASE_GOAL_Y;
    public double distance = 0.0;
    public double targetVel = 0.0;
    public double targetTicks = TURRET_CENTER_POS;

    // Internal smoothing & hardware write-caching state
    private double smoothedTargetVel = 0.0;
    private boolean wasOutOfRange = false;
    private boolean lastShooterOff = false;
    private double lastTurretPos = Double.NaN;
    private double lastShooterVel = Double.NaN;

    public TurretShooter(RobotHardware hw) {
        this.hw = hw;
    }

    public void toggleTurret() {
        turretOn = !turretOn;
    }

    public void toggleShooter() {
        shooterOn = !shooterOn;
    }

    public void adjustHeading(int deltaDegrees) {
        headingOffset += deltaDegrees;
    }

    public void adjustVelocity(int deltaTicksPerSec) {
        velocityOffset += deltaTicksPerSec;
    }

    /** Returns true only when the flywheel is enabled and the turret is not against its hard stop. */
    public boolean isReadyToFeed() {
        return shooterOn && turretInRange;
    }

    public double getCommandedVelocity() {
        return shooterOn ? smoothedTargetVel : 0.0;
    }

    public double getActualVelocity() {
        return shooterOn ? hw.Shooter.getVelocity() : 0.0;
    }

    /**
     * Updates turret aiming and flywheel velocity from the robot's current pose.
     *
     * @return true for one frame when the turret first hits its 355° travel limit (triggers rumble)
     */
    public boolean update(Localization loc) {
        // Measure loop delta time (seconds) for smooth flywheel acceleration ramping
        double dtSeconds;
        if (!loopTimerStarted) {
            dtSeconds = 0.02;
            loopTimerStarted = true;
        } else {
            dtSeconds = Range.clip(loopTimer.seconds(), 0.001, 0.1);
        }
        loopTimer.reset();

        boolean hitTravelLimitThisFrame;

        if (!loc.pinpointOK) {
            // Fallback mode if Pinpoint is disconnected/faulted: center turret + fixed shooter speed
            targetVel = FALLBACK_SHOOTER_VEL;
            targetTicks = Range.clip(TURRET_CENTER_POS + (headingOffset / SERVO_MAX_RANGE), 0.0, 1.0);
            turretInRange = true;
            wasOutOfRange = false;
            hitTravelLimitThisFrame = false;
        } else {
            // 1. Choose which side of the goal to target based on which half of the field we are on.
            //    Within X = [-3", +3"], keep the previous side so the turret doesn't flip at midfield.
            double baseGoalX;
            if (loc.x > 3.0) {
                baseGoalX = BASE_GOAL_X_POS;
            } else if (loc.x < -3.0) {
                baseGoalX = BASE_GOAL_X_NEG;
            } else if (goalX >= 0.0) {
                baseGoalX = BASE_GOAL_X_POS;
            } else {
                baseGoalX = BASE_GOAL_X_NEG;
            }

            // Shift the virtual aim point slightly as the robot moves toward the side walls
            // to compensate for steep entry angles into the goal opening.
            double yOffset = loc.y - BASE_GOAL_Y;
            double maxWallDist = (yOffset >= 0.0) ? POS_MAX_WALL_DIST : NEG_MAX_WALL_DIST;
            double sideRatio = Range.clip(yOffset / maxWallDist, -1.0, 1.0);
            double sideShift = sideRatio * MAX_SIDE_SHIFT;
            double depthShift = Math.abs(sideRatio) * MAX_X_SIDE_SHIFT;

            if (baseGoalX < 0.0) {
                goalY = BASE_GOAL_Y - sideShift;
                goalX = baseGoalX + depthShift;
            } else {
                goalY = BASE_GOAL_Y + sideShift;
                goalX = baseGoalX - depthShift;
            }

            // 2. Compute the turret pivot's field coordinates and distance to the goal
            double headingRad = Math.toRadians(loc.yaw);
            double turretX = loc.x + TURRET_OFFSET_FORWARD * Math.cos(headingRad);
            double turretY = loc.y + TURRET_OFFSET_FORWARD * Math.sin(headingRad);

            double dx = goalX - turretX;
            double dy = goalY - turretY;
            distance = Math.hypot(dx, dy);

            // 3. Calculate target flywheel speed from the cubic distance curve
            double sideVelTrim = (loc.x > 0.0) ? POS_SIDE_VEL_TRIM : 0.0;
            targetVel = calculateShooterVelocity(distance) + sideVelTrim;

            // 4. Calculate turret angle relative to the robot, including manual & side trims
            double fieldAngleToGoalDeg = Math.toDegrees(Math.atan2(dy, dx));
            double sideHeadTrim = (loc.x > 0.0) ? POS_SIDE_HEADING_TRIM : 0.0;
            double rawTurretDeg = fieldAngleToGoalDeg + 180.0 - loc.yaw + headingOffset + sideHeadTrim;
            double desiredTurretDeg = wrapAngle0To360(rawTurretDeg);

            // Check whether the angle falls within the servo's reachable [0°, 355°] travel
            turretInRange = (desiredTurretDeg <= SERVO_MAX_RANGE);

            double clampedTurretDeg;
            if (turretInRange) {
                clampedTurretDeg = desiredTurretDeg;
            } else if (desiredTurretDeg >= DEAD_ZONE_MIDPOINT_DEG) {
                clampedTurretDeg = 0.0;             // Closer to the 0° physical stop
            } else {
                clampedTurretDeg = SERVO_MAX_RANGE; // Closer to the 355° physical stop
            }

            // Convert degrees [0, 355] to normalized servo position [0.0, 1.0]
            targetTicks = Range.clip(clampedTurretDeg / SERVO_MAX_RANGE, 0.0, 1.0);

            // Trigger a single warning rumble when the turret first enters the unreachable zone
            boolean outOfRange = turretOn && !turretInRange;
            hitTravelLimitThisFrame = outOfRange && !wasOutOfRange;
            wasOutOfRange = outOfRange;
        }

        // 5. Command the Turret servo (park at center if auto-aim is toggled off)
        double turretCmd = turretOn ? targetTicks : TURRET_CENTER_POS;
        if (hw.hasChanged(turretCmd, lastTurretPos, 0.002)) {
            hw.Turret.setPosition(turretCmd);
            lastTurretPos = turretCmd;
        }

        // 6. Command the Shooter flywheel motor
        if (shooterOn) {
            // When turning back ON while the wheel is still coasting, start ramping from its live speed
            if (lastShooterOff || Double.isNaN(lastShooterVel)) {
                smoothedTargetVel = Range.clip(hw.Shooter.getVelocity(), 0.0, MAX_SHOOTER_VEL);
            }

            double desiredVel = Range.clip(targetVel + velocityOffset, 0.0, MAX_SHOOTER_VEL);
            double maxVelChange = MAX_ACCEL_PER_SEC * dtSeconds;
            smoothedTargetVel += Range.clip(desiredVel - smoothedTargetVel, -maxVelChange, maxVelChange);

            if (hw.hasChanged(smoothedTargetVel, lastShooterVel, 5.0)) {
                hw.Shooter.setVelocity(smoothedTargetVel);
                lastShooterVel = smoothedTargetVel;
                lastShooterOff = false;
            }
        } else {
            smoothedTargetVel = 0.0;
            if (!lastShooterOff) {
                // Stop velocity-controlled motor with setVelocity(0.0) so the FTC SDK's
                // internal power cache never drops rapid ON -> OFF toggles.
                hw.Shooter.setVelocity(0.0);
                lastShooterOff = true;
                lastShooterVel = Double.NaN;
            }
        }

        return hitTravelLimitThisFrame;
    }

    /** Evaluates the cubic distance-to-velocity curve: A*d^3 + B*d^2 + C*d + D. */
    private static double calculateShooterVelocity(double distInches) {
        double d2 = distInches * distInches;
        double d3 = d2 * distInches;
        return (SHOOTER_A * d3) + (SHOOTER_B * d2) + (SHOOTER_C * distInches) + SHOOTER_D;
    }

    /** Wraps any angle in degrees into the [0.0, 360.0) range. */
    private static double wrapAngle0To360(double angleDeg) {
        double rem = angleDeg % 360.0;
        if (rem >= 0.0) {
            return rem;
        }
        double wrapped = rem + 360.0;
        return (wrapped >= 360.0) ? 0.0 : wrapped;
    }
}
