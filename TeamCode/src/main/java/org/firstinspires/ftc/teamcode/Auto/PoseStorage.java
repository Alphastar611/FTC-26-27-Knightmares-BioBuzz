package org.firstinspires.ftc.teamcode.Auto;

import com.pedropathing.math.Pose;

public class PoseStorage {
    public static volatile Pose currentPose = null;
    public static volatile boolean hasAutoPose = false;

    public static void reset() {
        currentPose = null;
        hasAutoPose = false;
    }
}
