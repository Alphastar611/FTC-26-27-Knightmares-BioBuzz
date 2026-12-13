package org.firstinspires.ftc.teamcode.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@Autonomous(name = "Drive Forward", group = "park")
public class DriveForward extends LinearOpMode {

    private DcMotor FL, BL, FR, BR;

    @Override
    public void runOpMode() {
        // Names must match your Robot Configuration
        FL = hardwareMap.get(DcMotor.class, "FL");
        BL = hardwareMap.get(DcMotor.class, "BL");
        FR = hardwareMap.get(DcMotor.class, "FR");
        BR = hardwareMap.get(DcMotor.class, "BR");


        // Reverse the right side so positive power drives in the intended direction
        FR.setDirection(DcMotor.Direction.REVERSE);
        BR.setDirection(DcMotor.Direction.REVERSE);
        FL.setDirection(DcMotor.Direction.FORWARD);
        BL.setDirection(DcMotor.Direction.FORWARD);

        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Clear any previous odometry Auto pose so TeleOp uses its standalone default start pose
        PoseStorage.reset();
        telemetry.addData("Status", "READY FOR START (Timed Park)");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        try {
            // Drive forward
            setPower(0.25);
            sleep(250); // 0.25 seconds - adjust for distance
        } finally {
            // Always stop motors even if interrupted mid-sleep
            setPower(0);
        }
        requestOpModeStop();
    }

    private void setPower(double power) {
        FL.setPower(power);
        BL.setPower(power);
        FR.setPower(power);
        BR.setPower(power);
    }
}