package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Feeder {

    public static final double TRANSFER_FEED_VEL = 2800.0;
    public static final double TRANSFER_IDLE_POWER = -0.15;

    // Threshold in Amps - tune this by testing what current your motor pulls when holding an element
    public static final double CURRENT_JAM_THRESHOLD = 5.0;
    public static final double CURRENT_CHECK_INTERVAL_MS = 50.0;
    // Blanking window after intake spin-up to reject motor startup inrush spikes
    public static final double INTAKE_SPINUP_BLANKING_MS = 150.0;
    private static final int PICKUP_LED_DURATION_MS = 1500;

    private final RobotHardware Hardware;
    private final ElapsedTime currentCheckTimer = new ElapsedTime();
    private final ElapsedTime intakeSpinupTimer = new ElapsedTime();
    private final ElapsedTime pickupLedTimer = new ElapsedTime();
    public boolean flowerOn = false;

    private double flowerDownPos = 0.35;
    private boolean isFeeding = false;
    private boolean lastTransferWasVel = true;
    private double lastIntakePower = Double.NaN;
    private double lastTransferCmd = Double.NaN;
    private double lastFlowerPos = Double.NaN;

    // Flags to ensure rumble/LED only triggers once per pickup event and restores continuous Blue LED cleanly
    private boolean intakeActive = false;
    private boolean hasTriggeredFeedback = false;
    private boolean pickupLedActive = false;

    public Feeder(RobotHardware hw) {
        this.Hardware = hw;
    }

    public void toggleFlower() {
        flowerOn = !flowerOn;
    }

    public void adjustFlowerDownPos(double delta) {
        flowerDownPos = Range.clip(flowerDownPos + delta, 0.0, 1.0);
    }

    public double getFlowerDownPos() {
        return flowerDownPos;
    }

    public void update(double rightTrigger, double leftTrigger, boolean rightBumper, boolean turretInRange, Gamepad driverGamepad) {
        update(rightTrigger, leftTrigger, rightBumper, turretInRange, driverGamepad, true);
    }

    public void update(double rightTrigger, double leftTrigger, boolean rightBumper, boolean turretInRange, Gamepad driverGamepad, boolean allowLedRestore) {
        // Trigger hysteresis with safety check
        if (!isFeeding && rightTrigger > 0.15 && turretInRange) {
            isFeeding = true;
        } else if (isFeeding && (rightTrigger < 0.05 || !turretInRange)) {
            isFeeding = false;
        }

        // Transfer logic...
        if (isFeeding) {
            if (!lastTransferWasVel) {
                Hardware.Transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                lastTransferWasVel = true;
            }
            if (Hardware.needsWrite(TRANSFER_FEED_VEL, lastTransferCmd, 5.0, 4)) {
                Hardware.Transfer.setVelocity(TRANSFER_FEED_VEL);
                lastTransferCmd = TRANSFER_FEED_VEL;
            }
        } else {
            if (lastTransferWasVel) {
                Hardware.Transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                lastTransferWasVel = false;
            }
            if (Hardware.needsWrite(TRANSFER_IDLE_POWER, lastTransferCmd, 0.001, 4)) {
                Hardware.Transfer.setPower(TRANSFER_IDLE_POWER);
                lastTransferCmd = TRANSFER_IDLE_POWER;
            }
        }

        // Intake power logic
        double triggerDiff = leftTrigger - rightTrigger;
        double intakePower = isFeeding ? 1.0
                : rightBumper ? -1.0
                : (Math.abs(triggerDiff) < DriveTrain.STICK_DEADBAND ? 0.0 : triggerDiff);

        if (Hardware.needsWrite(intakePower, lastIntakePower, 0.001, 5)) {
            Hardware.Intake.setPower(intakePower);
            lastIntakePower = intakePower;
        }

        // --- CURRENT MONITORING & CONTROLLER FEEDBACK (throttled + inrush-blanked) ---
        if (intakePower > 0.1) {
            if (!intakeActive) {
                intakeActive = true;
                intakeSpinupTimer.reset();
                currentCheckTimer.reset();
            } else if (!hasTriggeredFeedback
                    && intakeSpinupTimer.milliseconds() >= INTAKE_SPINUP_BLANKING_MS
                    && currentCheckTimer.milliseconds() >= CURRENT_CHECK_INTERVAL_MS) {
                currentCheckTimer.reset();
                double intakeCurrent = Hardware.Intake.getCurrent(CurrentUnit.AMPS);
                if (intakeCurrent > CURRENT_JAM_THRESHOLD) {
                    // Turn PS5 controller light Red for 1.5 seconds (RGB values range from 0.0 to 1.0)
                    driverGamepad.setLedColor(1.0, 0.0, 0.0, PICKUP_LED_DURATION_MS);

                    // Rumble both motors at 80% intensity for 400 milliseconds
                    driverGamepad.rumble(0.8, 0.8, 400);

                    pickupLedTimer.reset();
                    pickupLedActive = true;
                    hasTriggeredFeedback = true; // Lock so it doesn't repeat continuously while holding
                }
            }
        } else {
            intakeActive = false;
            if (intakePower <= 0.0) {
                // Reset the trigger flag once the intake stops or reverses
                hasTriggeredFeedback = false;
            }
        }

        if (pickupLedActive && pickupLedTimer.milliseconds() >= PICKUP_LED_DURATION_MS) {
            pickupLedActive = false;
            if (allowLedRestore) {
                driverGamepad.setLedColor(0.0, 0.0, 1.0, Gamepad.LED_DURATION_CONTINUOUS);
            }
        }
        // ------------------------------------------------

        // Flower servo logic
        double flowerCmd = flowerOn ? flowerDownPos : 0.025;
        if (Hardware.needsWrite(flowerCmd, lastFlowerPos, 0.001, 7)) {
            Hardware.FlowerMechanism.setPosition(flowerCmd);
            lastFlowerPos = flowerCmd;
        }
    }
}