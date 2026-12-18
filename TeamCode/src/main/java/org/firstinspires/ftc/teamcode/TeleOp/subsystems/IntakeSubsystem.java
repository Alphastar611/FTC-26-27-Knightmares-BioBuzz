package org.firstinspires.ftc.teamcode.TeleOp.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.qualcomm.robotcore.hardware.DcMotor;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.teamcode.TeleOp.hardware.TeleOpHardware;

/**
 * Intake and transfer subsystem with trigger deadband filtering and Lynx write-caching.
 */
public class IntakeSubsystem {

    private static final double TRIGGER_DEADBAND = 0.05;
    private static final double POWER_WRITE_TOLERANCE = 0.005;

    private final DcMotor intake;
    private double lastPower = Double.NaN;

    public IntakeSubsystem(TeleOpHardware hardware) {
        this.intake = hardware.intake;
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** Sets intake motor power from analog triggers (left trigger intakes, right trigger reverses). */
    public void setTriggerPower(double intakeTrigger, double outtakeTrigger) {
        double rawPower = intakeTrigger - outtakeTrigger;
        double filteredPower = (Math.abs(rawPower) < TRIGGER_DEADBAND) ? 0.0 : rawPower;
        setPower(filteredPower);
    }

    /** Sets intake power directly, skipping duplicate writes over the REV Lynx bus. */
    public void setPower(double power) {
        if (TeleOpHardware.hasPowerChanged(power, lastPower, POWER_WRITE_TOLERANCE)) {
            intake.setPower(power);
            lastPower = power;
        }
    }

    public void stop() {
        setPower(0.0);
    }

    /** Default continuous Ivy command for analog trigger control of the intake. */
    public Command teleOpIntakeCommand(
            DoubleSupplier intakeTriggerSupplier,
            DoubleSupplier outtakeTriggerSupplier
    ) {
        return infinite(() -> setTriggerPower(
                intakeTriggerSupplier.getAsDouble(),
                outtakeTriggerSupplier.getAsDouble()
        ))
                .requiring(this)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND)
                .setEnd(endCondition -> stop());
    }
}
//