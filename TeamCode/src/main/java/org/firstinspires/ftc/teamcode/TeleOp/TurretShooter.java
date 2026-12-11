package org.firstinspires.ftc.teamcode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class TurretShooter {

    // Cubic Shooter Curve (-0.00595183x^3 + 1.01756x^2 - 50.807x + 2220.21)
    public static final double SHOOTER_A = -0.00595183;
    public static final double SHOOTER_B = 1.01756;
    public static final double SHOOTER_C = -50.807;
    public static final double SHOOTER_D = 2220.21;
    public static final double POS_SIDE_VEL_TRIM = -40;
    public static final double MAX_SHOOTER_VEL = 1700.0;
    public static final double FALLBACK_SHOOTER_VEL = 1500.0;
    public static final double SHOT_TIME = 0.65;
    // Gain converting radial target velocity (in/sec) to flywheel compensation (ticks/sec per in/sec)
    public static final double RADIAL_VEL_KF = 1.0;
    public static final double MAX_VEL_CORRECTION = 300.0;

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
    public static final double TURRET_KF = 0.275;
    public static final double POS_SIDE_HEADING_TRIM = -3.0;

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
    public double velCorrection = 0;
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

    public double getCommandedVelocity() {
        return shooterOn ? smoothedTargetVel : 0;
    }

    public double getActualVelocity() {
        return shooterOn ? hw.Shooter.getVelocity() : 0;
    }

    /** Updates aiming math, shoot-on-the-move prediction, and hardware; returns true on travel limit. */
    public boolean update(Localization loc) {
        // Calculate loop delta time for accurate slew-rate limiting
        long nowNs = System.nanoTime();
        double dt = (lastLoopTimeNs == 0) ? 0.02 : clamp((nowNs - lastLoopTimeNs) / 1e9, 0.001, 0.1);
        lastLoopTimeNs = nowNs;

        boolean triggerRumble;
        if (!loc.pinpointOK) {
            targetVel = FALLBACK_SHOOTER_VEL;
            velCorrection = 0;
            targetTicks = clamp(0.52 + (headingOffset / SERVO_MAX_RANGE), 0.0, 1.0);
            turretInRange = true;
            wasOutOfRange = false;
            triggerRumble = false;
        } else {
            // 1. Dynamic Goal X & Y
            double baseGoalX = (loc.x > 3.0) ? BASE_GOAL_X_POS
                    : (loc.x < -3.0) ? BASE_GOAL_X_NEG
                    : (goalX >= 0 ? BASE_GOAL_X_POS : BASE_GOAL_X_NEG);

            double yOffset = loc.y - BASE_GOAL_Y;
            double maxWallDist = (yOffset >= 0) ? (FIELD_HALF_WIDTH - BASE_GOAL_Y) : (FIELD_HALF_WIDTH + BASE_GOAL_Y);
            double sideRatio = clamp(yOffset / maxWallDist, -1.0, 1.0);
            double sideShift = sideRatio * MAX_SIDE_SHIFT;
            double depthShift = Math.abs(sideRatio) * MAX_X_SIDE_SHIFT;

            goalY = (baseGoalX < 0) ? (BASE_GOAL_Y - sideShift) : (BASE_GOAL_Y + sideShift);
            goalX = (baseGoalX < 0) ? (baseGoalX + depthShift) : (baseGoalX - depthShift);

            // 2. Turret Position & Distances
            double turretX = loc.x + TURRET_OFFSET_FORWARD * Math.cos(loc.yawRad);
            double turretY = loc.y + TURRET_OFFSET_FORWARD * Math.sin(loc.yawRad);

            double dx = goalX - turretX;
            double dy = goalY - turretY;
            distance = Math.sqrt(dx * dx + dy * dy);

            // Shoot-on-the-move kinematic projection (Virtual Target Offset)
            double vDeltaX = dx - loc.velX * SHOT_TIME;
            double vDeltaY = dy - loc.velY * SHOT_TIME;
            double virtualDist = Math.sqrt(vDeltaX * vDeltaX + vDeltaY * vDeltaY);

            // 3. Shooter Velocity & Radial-Velocity Correction (monotonic across all field distances)
            double sideVelTrim = (loc.x > 0) ? POS_SIDE_VEL_TRIM : 0;
            double baseCurveVel = shooterCurve(distance);
            targetVel = baseCurveVel + sideVelTrim;
            double radialVelInPerSec = (virtualDist - distance) / SHOT_TIME;
            velCorrection = clamp(RADIAL_VEL_KF * radialVelInPerSec, -MAX_VEL_CORRECTION, MAX_VEL_CORRECTION);

            // 4. Turret Angle with Lead Compensation (apply trims before range check)
            double targetAngle = AngleUnit.DEGREES.normalize(Math.toDegrees(Math.atan2(vDeltaY, vDeltaX)) + 180);
            double leadAngle = clamp(TURRET_KF * loc.headingVel, -15, 15);
            double rawTurret = (((targetAngle - leadAngle) - loc.yaw) % 360 + 360) % 360;
            double sideHeadTrim = (loc.x > 0) ? POS_SIDE_HEADING_TRIM : 0;
            double adjustedTurret = ((rawTurret + headingOffset + sideHeadTrim) % 360 + 360) % 360;

            boolean inRange = adjustedTurret <= SERVO_MAX_RANGE;
            turretInRange = inRange;

            double normalized = inRange
                    ? adjustedTurret
                    : (adjustedTurret >= (SERVO_MAX_RANGE + 360) / 2.0 ? 0 : SERVO_MAX_RANGE);

            targetTicks = clamp(normalized / SERVO_MAX_RANGE, 0.0, 1.0);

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
            double rawCmdVel = clamp(targetVel + velCorrection + velocityOffset, 0, MAX_SHOOTER_VEL);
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
                hw.Shooter.setPower(0);
                lastShooterOff = true;
                lastShooterVel = Double.NaN;
            }
        }

        return triggerRumble;
    }

    private double shooterCurve(double dist) {
        return ((SHOOTER_A * dist + SHOOTER_B) * dist + SHOOTER_C) * dist + SHOOTER_D;
    }

    private double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }
}