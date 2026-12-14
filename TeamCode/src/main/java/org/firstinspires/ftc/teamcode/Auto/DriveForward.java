package org.firstinspires.ftc.teamcode.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * Simple fallback Autonomous that drives straight forward on a timer to park.
 * Does not require odometry; clears PoseStorage so MainTeleOp uses its default start pose.
 */
@Autonomous(name = "Drive Forward", group = "park")
public class DriveForward extends LinearOpMode {

    private static final double PARK_POWER = 0.25;
    private static final long PARK_DURATION_MS = 250;

    private DcMotor FL, BL, FR, BR;

    @Override
    public void runOpMode() {
        // Map drivetrain motors (names must match the Robot Configuration)
        FL = hardwareMap.get(DcMotor.class, "FL");
        BL = hardwareMap.get(DcMotor.class, "BL");
        FR = hardwareMap.get(DcMotor.class, "FR");
        BR = hardwareMap.get(DcMotor.class, "BR");

        // Configure directions and active braking so the robot stops crisply on the park mark
        FR.setDirection(DcMotor.Direction.REVERSE);
        BR.setDirection(DcMotor.Direction.REVERSE);
        FL.setDirection(DcMotor.Direction.FORWARD);
        BL.setDirection(DcMotor.Direction.FORWARD);

        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Clear any leftover odometry pose so TeleOp knows no pathing Auto was run
        PoseStorage.reset();
        telemetry.addData("Status", "READY FOR START (Timed Park)");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        try {
            setDrivePower(PARK_POWER);
            sleep(PARK_DURATION_MS);
        } finally {
            // Always halt motors even if Stop is pressed mid-sleep
            setDrivePower(0.0);
        }
        requestOpModeStop();
    }

    private void setDrivePower(double power) {
        FL.setPower(power);
        BL.setPower(power);
        FR.setPower(power);
        BR.setPower(power);
    }
}
