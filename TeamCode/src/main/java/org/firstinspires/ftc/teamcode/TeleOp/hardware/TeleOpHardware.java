package org.firstinspires.ftc.teamcode.TeleOp.hardware;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Hardware container and REV Lynx bulk-read manager for Command-Based TeleOp.
 * <p>
 * Puts both the Control Hub and Expansion Hub into {@link LynxModule.BulkCachingMode#MANUAL}
 * so all motor encoder position and velocity queries share a single consolidated Lynx bulk
 * read packet per Hub per control loop.
 */
public class TeleOpHardware {

    public final GoBildaPinpointDriver pinpoint;
    public final DcMotorEx turret;
    public final DcMotorEx leftShooter;
    public final DcMotorEx rightShooter;
    public final DcMotor frontLeft;
    public final DcMotor backLeft;
    public final DcMotor frontRight;
    public final DcMotor backRight;
    public final DcMotor intake;

    private final LynxModule[] lynxHubs;

    public TeleOpHardware(HardwareMap hardwareMap) {
        // 1. Discover all REV Lynx hubs (Control Hub + Expansion Hub) and enable MANUAL bulk reads
        lynxHubs = hardwareMap.getAll(LynxModule.class).toArray(new LynxModule[0]);
        for (LynxModule hub : lynxHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // 2. Map sensors and actuators (tryGet keeps TeleOp operational even if Pinpoint I2C faults)
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");
        turret = hardwareMap.get(DcMotorEx.class, "Turret");
        leftShooter = hardwareMap.get(DcMotorEx.class, "LeftShooter");
        rightShooter = hardwareMap.get(DcMotorEx.class, "RightShooter");
        frontLeft = hardwareMap.get(DcMotor.class, "FL");
        backLeft = hardwareMap.get(DcMotor.class, "BL");
        frontRight = hardwareMap.get(DcMotor.class, "FR");
        backRight = hardwareMap.get(DcMotor.class, "BR");
        intake = hardwareMap.get(DcMotor.class, "Intake");
    }

    /**
     * Clears every REV Lynx Hub's bulk sensor cache once at the start of each control loop.
     * The first sensor/encoder read on each Hub in the loop will fetch a fresh bulk packet,
     * and all subsequent reads on that Hub in the same loop return instantaneously from RAM.
     */
    public void clearBulkCaches() {
        for (LynxModule hub : lynxHubs) {
            hub.clearBulkCache();
        }
    }

    /**
     * Returns true when a motor power command changed enough to justify a Lynx bus write.
     * Always transmits exact 0.0 immediately so motors never creep when sticks return to rest.
     */
    public static boolean hasPowerChanged(double newPower, double lastPower, double tolerance) {
        if (Double.isNaN(lastPower)) {
            return true;
        }
        if (newPower == 0.0) {
            return lastPower != 0.0;
        }
        return Math.abs(newPower - lastPower) > tolerance;
    }

    /** Safely stops all motors when the OpMode ends or aborts. */
    public void stopAll() {
        try {
            leftShooter.setVelocity(0.0);
            rightShooter.setVelocity(0.0);
            leftShooter.setPower(0.0);
            rightShooter.setPower(0.0);
            turret.setPower(0.0);
            intake.setPower(0.0);
            frontLeft.setPower(0.0);
            backLeft.setPower(0.0);
            frontRight.setPower(0.0);
            backRight.setPower(0.0);
        } catch (Exception ignored) {
        }
    }
}
