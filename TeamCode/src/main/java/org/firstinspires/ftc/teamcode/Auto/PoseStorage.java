package org.firstinspires.ftc.teamcode.Auto;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.BufferedReader;
import java.io.PrintWriter;

public class PoseStorage {
    // Uses Android's internal app files directory safely
    private static final File poseFile = new File(AppUtil.getDefContext().getFilesDir(), "pose_cache.txt");

    // Save pose to file continuously during Auto
    public static void savePose(Pose pose) {
        if (pose == null) return;
        try (PrintWriter writer = new PrintWriter(new FileWriter(poseFile))) {
            writer.println(pose.x());
            writer.println(pose.y());
            writer.println(pose.heading());
        } catch (Exception e) {
            // Fallback or ignore if write fails mid-loop
        }
    }

    // Read saved pose when Tele-Op starts
    public static Pose readPose() {
        if (!poseFile.exists()) {
            return new Pose(0, 0, 0); // Default fallback if no file exists
        }
        try (BufferedReader reader = new BufferedReader(new FileReader(poseFile))) {
            double x = Double.parseDouble(reader.readLine());
            double y = Double.parseDouble(reader.readLine());
            double heading = Double.parseDouble(reader.readLine());
            return new Pose(x, y, heading);
        } catch (Exception e) {
            return new Pose(0, 0, 0);
        }
    }
}