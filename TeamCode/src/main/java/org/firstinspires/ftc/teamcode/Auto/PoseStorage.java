package org.firstinspires.ftc.teamcode.Auto;

import com.pedropathing.math.Pose;

/**
 * Shared in-memory storage used to pass the robot's ending Autonomous field pose
 * directly into MainTeleOp so drivers don't have to re-zero the robot between periods.
 */
public class PoseStorage {

    // Latest valid PedroPathing pose [0..144 inches] recorded during Autonomous
    public static volatile Pose currentPose = null;
    public static volatile boolean hasAutoPose = false;

    /** Clears any stored Autonomous pose so TeleOp falls back to its standalone start pose. */
    public static void reset() {
        currentPose = null;
        hasAutoPose = false;
    }
}
