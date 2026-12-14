package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Controls the Intake, Transfer wheel, Flower servo mechanism, and game-element
 * pickup feedback (gamepad rumble + PS5 LED alert) during TeleOp.
 */
public class Feeder {

    // Transfer motor feed speed (ticks/sec) and reverse holdback power when not shooting
    public static final double TRANSFER_FEED_VEL = 2800.0;
    public static final double TRANSFER_IDLE_POWER = -0.15;

    // Flower servo preset positions
    public static final double FLOWER_UP_POS = 0.025;
    public static final double DEFAULT_FLOWER_DOWN_POS = 0.35;

    // Intake current monitoring settings for detecting when an element enters the intake
    public static final double CURRENT_JAM_THRESHOLD = 5.0;        // Amps
    public static final double CURRENT_CHECK_INTERVAL_MS = 50.0;   // Poll every 50 ms
    public static final double INTAKE_SPINUP_BLANKING_MS = 150.0;  // Ignore motor startup spike
    private static final int PICKUP_LED_DURATION_MS = 1500;

    private final RobotHardware hardware;
    private final ElapsedTime currentCheckTimer = new ElapsedTime();
    private final ElapsedTime intakeSpinupTimer = new ElapsedTime();
    private final ElapsedTime pickupLedTimer = new ElapsedTime();

    public boolean flowerOn = false;
    private double flowerDownPos = DEFAULT_FLOWER_DOWN_POS;

    // Feeding & hardware write-caching state
    private boolean isFeeding = false;
    private boolean lastTransferWasVel = true;
    private double lastIntakePower = Double.NaN;
    private double lastTransferCmd = Double.NaN;
    private double lastFlowerPos = Double.NaN;

    // One-shot pickup feedback flags (ensures rumble/LED triggers once per intake cycle)
    private boolean intakeActive = false;
    private boolean hasTriggeredFeedback = false;
    private boolean pickupLedActive = false;

    public Feeder(RobotHardware hw) {
        this.hardware = hw;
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

    public void update(
            double rightTrigger,
            double leftTrigger,
            boolean rightBumper,
            boolean readyToFeed,
            Gamepad driverGamepad
    ) {
        update(rightTrigger, leftTrigger, rightBumper, readyToFeed, driverGamepad, true);
    }

    /**
     * Updates Transfer, Intake, pickup LED/rumble feedback, and Flower servo position.
     *
     * @param rightTrigger    Shoot/feed trigger [0.0, 1.0]
     * @param leftTrigger     Intake trigger [0.0, 1.0]
     * @param rightBumper     Full-speed outtake button
     * @param readyToFeed     True if the shooter is ON and the turret is aimed within travel limits
     * @param driverGamepad   Driver 1 gamepad for pickup rumble & LED alerts
     * @param allowLedRestore True if Driver 1's LED should return to Blue after a pickup alert
     */
    public void update(
            double rightTrigger,
            double leftTrigger,
            boolean rightBumper,
            boolean readyToFeed,
            Gamepad driverGamepad,
            boolean allowLedRestore
    ) {
        // 1. Shoot trigger hysteresis: press past 15% to start feeding, release below 5% to stop.
        //    Automatically blocks feeding if the shooter is off or the turret is out of range.
        if (!isFeeding && rightTrigger > 0.15 && readyToFeed) {
            isFeeding = true;
        } else if (isFeeding && (rightTrigger < 0.05 || !readyToFeed)) {
            isFeeding = false;
        }

        // 2. Transfer motor: feed forward using velocity PID when shooting; hold back gently otherwise
        if (isFeeding) {
            if (!lastTransferWasVel) {
                hardware.Transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                lastTransferWasVel = true;
            }
            if (hardware.hasChanged(TRANSFER_FEED_VEL, lastTransferCmd, 5.0)) {
                hardware.Transfer.setVelocity(TRANSFER_FEED_VEL);
                lastTransferCmd = TRANSFER_FEED_VEL;
            }
        } else {
            if (lastTransferWasVel) {
                hardware.Transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                lastTransferWasVel = false;
            }
            if (hardware.hasChanged(TRANSFER_IDLE_POWER, lastTransferCmd, 0.001)) {
                hardware.Transfer.setPower(TRANSFER_IDLE_POWER);
                lastTransferCmd = TRANSFER_IDLE_POWER;
            }
        }

        // 3. Intake motor power priority:
        //    1) Full forward while feeding a shot
        //    2) Full reverse while holding Right Bumper (clear jams / outtake)
        //    3) Proportional trigger control (Left Trigger intakes, Right Trigger reverses if blocked)
        double intakePower;
        if (isFeeding) {
            intakePower = 1.0;
        } else if (rightBumper) {
            intakePower = -1.0;
        } else {
            double triggerDiff = leftTrigger - rightTrigger;
            intakePower = (Math.abs(triggerDiff) < DriveTrain.STICK_DEADBAND) ? 0.0 : triggerDiff;
        }

        if (hardware.hasChanged(intakePower, lastIntakePower, 0.001)) {
            hardware.Intake.setPower(intakePower);
            lastIntakePower = intakePower;
        }

        // 4. Intake current spike detection -> vibrate controller & flash Red LED on pickup
        updatePickupFeedback(intakePower, driverGamepad, allowLedRestore);

        // 5. Flower mechanism servo (DOWN when toggled on, UP otherwise)
        double flowerCmd = flowerOn ? flowerDownPos : FLOWER_UP_POS;
        if (hardware.hasChanged(flowerCmd, lastFlowerPos, 0.001)) {
            hardware.FlowerMechanism.setPosition(flowerCmd);
            lastFlowerPos = flowerCmd;
        }
    }

    /** Monitors intake current draw to alert Driver 1 once when a game element is picked up. */
    private void updatePickupFeedback(
            double intakePower,
            Gamepad driverGamepad,
            boolean allowLedRestore
    ) {
        if (intakePower > 0.1) {
            if (!intakeActive) {
                // Start the 150ms startup blanking window so motor spin-up current doesn't false-trigger
                intakeActive = true;
                intakeSpinupTimer.reset();
                currentCheckTimer.reset();
            } else if (!hasTriggeredFeedback
                    && intakeSpinupTimer.milliseconds() >= INTAKE_SPINUP_BLANKING_MS
                    && currentCheckTimer.milliseconds() >= CURRENT_CHECK_INTERVAL_MS) {
                currentCheckTimer.reset();
                double intakeAmps = hardware.Intake.getCurrent(CurrentUnit.AMPS);
                if (intakeAmps > CURRENT_JAM_THRESHOLD) {
                    driverGamepad.setLedColor(1.0, 0.0, 0.0, PICKUP_LED_DURATION_MS);
                    driverGamepad.rumble(0.8, 0.8, 400);
                    pickupLedTimer.reset();
                    pickupLedActive = true;
                    hasTriggeredFeedback = true;
                }
            }
        } else {
            intakeActive = false;
            if (intakePower <= 0.0) {
                // Re-arm pickup feedback once the driver releases or reverses the intake
                hasTriggeredFeedback = false;
            }
        }

        // Restore Driver 1's steady Blue LED once the 1.5s Red pickup flash finishes
        if (pickupLedActive && pickupLedTimer.milliseconds() >= PICKUP_LED_DURATION_MS) {
            pickupLedActive = false;
            if (allowLedRestore) {
                driverGamepad.setLedColor(0.0, 0.0, 1.0, Gamepad.LED_DURATION_CONTINUOUS);
            }
        }
    }
}
