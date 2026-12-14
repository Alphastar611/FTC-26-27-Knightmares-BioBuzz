package org.firstinspires.ftc.teamcode.TeleOp;

public class TurretShooter {

    // Cubic Shooter Curve (-0.00595183x^3 + 1.01756x^2 - 50.807x + 2220.21)
    public static final double SHOOTER_A = -0.00595183;
    public static final double SHOOTER_B = 1.01756;
    public static final double SHOOTER_C = -50.807;
    public static final double SHOOTER_D = 2140.21;
    public static final double POS_SIDE_VEL_TRIM = 120;
    public static final double MAX_SHOOTER_VEL = 1700.0;
    public static final double FALLBACK_SHOOTER_VEL = 1500.0;

    // Slew-rate limit for shooter velocity smoothing (ticks/sec^2)
    public static final double MAX_ACCEL_PER_SEC = 3000.0;

    // Goal & Turret Geometry
    public static final double BASE_GOAL_X_NEG = -10.0;
    public static final double BASE_GOAL_X_POS = 10.0;
    public static final double BASE_GOAL_Y = 16.5;
    public static final double MAX_SIDE_SHIFT = 6.0;
    public static final double MAX_X_SIDE_SHIFT = 4.0;
    public static final double FIELD_HALF_WIDTH = 72.0;

    public static final double TURRET_OFFSET_FORWARD = -2.0;
    public static final double SERVO_MAX_RANGE = 355.0;
    public static final double POS_SIDE_HEADING_TRIM = -3.0;

    private static final double POS_MAX_WALL_DIST = FIELD_HALF_WIDTH - BASE_GOAL_Y;
    private static final double NEG_MAX_WALL_DIST = FIELD_HALF_WIDTH + BASE_GOAL_Y;
    private static final double INV_SERVO_MAX_RANGE = 1.0 / SERVO_MAX_RANGE;
    private static final double TRAVEL_GAP_MIDPOINT = (SERVO_MAX_RANGE + 360.0) * 0.5;

    private final RobotHardware hw;

    public boolean turretOn = true;
    public boolean shooterOn = true;
    public boolean turretInRange = true;
    public int headingOffset = 0;
    public int velocityOffset = 0;

    public double goalX = BASE_GOAL_X_NEG;
    public double goalY = BASE_GOAL_Y;
    public double distance = 0;
    public double targetVel = 0;
    public double targetTicks = 0.52;

    private double smoothedTargetVel = 0;
    private long lastLoopTimeNs = 0;
    private boolean wasOutOfRange = false;
    private boolean lastShooterOff = false;
    private double lastTurretPos = Double.NaN;
    private double lastShooterVel = Double.NaN;

    public TurretShooter(RobotHardware hw) {
        this.hw = hw;
    }

    public void toggleTurret() { turretOn = !turretOn; }
    public void toggleShooter() { shooterOn = !shooterOn; }
    public void adjustHeading(int delta) { headingOffset += delta; }
    public void adjustVelocity(int delta) { velocityOffset += delta; }

    public boolean isReadyToFeed() {
        return shooterOn && turretInRange;
    }

    public double getCommandedVelocity() {
        return shooterOn ? smoothedTargetVel : 0;
    }

    public double getActualVelocity() {
        return shooterOn ? hw.Shooter.getVelocity() : 0;
    }

    /** Updates static pose-to-goal aiming math and hardware; returns true on travel limit. */
    public boolean update(Localization loc) {
        // Calculate loop delta time for accurate slew-rate limiting
        long nowNs = System.nanoTime();
        double dt = (lastLoopTimeNs == 0) ? 0.02 : clamp((nowNs - lastLoopTimeNs) * 1e-9, 0.001, 0.1);
        lastLoopTimeNs = nowNs;

        boolean triggerRumble;
        if (!loc.pinpointOK) {
            targetVel = FALLBACK_SHOOTER_VEL;
            targetTicks = clamp(0.52 + (headingOffset * INV_SERVO_MAX_RANGE), 0.0, 1.0);
            turretInRange = true;
            wasOutOfRange = false;
            triggerRumble = false;
        } else {
            // 1. Dynamic Goal X & Y
            double baseGoalX = (loc.x > 3.0) ? BASE_GOAL_X_POS
                    : (loc.x < -3.0) ? BASE_GOAL_X_NEG
                    : (goalX >= 0 ? BASE_GOAL_X_POS : BASE_GOAL_X_NEG);

            double yOffset = loc.y - BASE_GOAL_Y;
            double maxWallDist = (yOffset >= 0) ? POS_MAX_WALL_DIST : NEG_MAX_WALL_DIST;
            double sideRatio = clamp(yOffset / maxWallDist, -1.0, 1.0);
            double sideShift = sideRatio * MAX_SIDE_SHIFT;
            double depthShift = Math.abs(sideRatio) * MAX_X_SIDE_SHIFT;

            goalY = (baseGoalX < 0) ? (BASE_GOAL_Y - sideShift) : (BASE_GOAL_Y + sideShift);
            goalX = (baseGoalX < 0) ? (baseGoalX + depthShift) : (baseGoalX - depthShift);

            // 2. Turret Position & Distance (reuses cached Localization heading trig)
            double turretX = loc.x + TURRET_OFFSET_FORWARD * loc.cosYaw;
            double turretY = loc.y + TURRET_OFFSET_FORWARD * loc.sinYaw;

            double dx = goalX - turretX;
            double dy = goalY - turretY;
            distance = Math.sqrt(dx * dx + dy * dy);

            // 3. Shooter Velocity (direct distance curve, shoot-on-the-move disabled)
            double sideVelTrim = (loc.x > 0) ? POS_SIDE_VEL_TRIM : 0;
            targetVel = shooterCurve(distance) + sideVelTrim;

            // 4. Direct Turret Angle (apply trims before range check in a single [0, 360) wrap)
            double sideHeadTrim = (loc.x > 0) ? POS_SIDE_HEADING_TRIM : 0;
            double adjustedTurret = wrap360(
                    Math.toDegrees(Math.atan2(dy, dx)) + 180.0 - loc.yaw + headingOffset + sideHeadTrim
            );

            boolean inRange = adjustedTurret <= SERVO_MAX_RANGE;
            turretInRange = inRange;

            double normalized = inRange
                    ? adjustedTurret
                    : (adjustedTurret >= TRAVEL_GAP_MIDPOINT ? 0 : SERVO_MAX_RANGE);

            targetTicks = clamp(normalized * INV_SERVO_MAX_RANGE, 0.0, 1.0);

            boolean outOfRange = turretOn && !inRange;
            triggerRumble = outOfRange && !wasOutOfRange;
            wasOutOfRange = outOfRange;
        }

        // 5. Actuate Turret & Shooter
        double turretCmd = turretOn ? targetTicks : 0.52;
        if (hw.needsWrite(turretCmd, lastTurretPos, 0.002, 6)) {
            hw.Turret.setPosition(turretCmd);
            lastTurretPos = turretCmd;
        }

        if (shooterOn) {
            if (lastShooterOff || Double.isNaN(lastShooterVel)) {
                smoothedTargetVel = clamp(hw.Shooter.getVelocity(), 0.0, MAX_SHOOTER_VEL);
            }
            double rawCmdVel = clamp(targetVel + velocityOffset, 0, MAX_SHOOTER_VEL);
            double maxDelta = MAX_ACCEL_PER_SEC * dt;
            smoothedTargetVel += clamp(rawCmdVel - smoothedTargetVel, -maxDelta, maxDelta);

            if (hw.needsWrite(smoothedTargetVel, lastShooterVel, 5.0, 8)) {
                hw.Shooter.setVelocity(smoothedTargetVel);
                lastShooterVel = smoothedTargetVel;
                lastShooterOff = false;
            }
        } else {
            smoothedTargetVel = 0;
            if (hw.refreshSlot == 8 || !lastShooterOff) {
                // Use setVelocity(0) on RUN_USING_ENCODER motor so LynxDcMotorController's
                // 500ms lastKnownPower cache cannot drop rapid ON -> OFF toggles
                hw.Shooter.setVelocity(0.0);
                lastShooterOff = true;
                lastShooterVel = Double.NaN;
            }
        }

        return triggerRumble;
    }

    private static double wrap360(double deg) {
        double rem = deg % 360.0;
        if (rem >= 0.0) return rem;
        double shifted = rem + 360.0;
        return shifted >= 360.0 ? 0.0 : shifted;
    }

    private double shooterCurve(double dist) {
        return ((SHOOTER_A * dist + SHOOTER_B) * dist + SHOOTER_C) * dist + SHOOTER_D;
    }

    private double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }
}