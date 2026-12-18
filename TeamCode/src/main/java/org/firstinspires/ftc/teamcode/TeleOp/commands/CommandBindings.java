package org.firstinspires.ftc.teamcode.TeleOp.commands;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * Rising-edge gamepad trigger binder for PedroPathing Ivy's {@link Scheduler}.
 * <p>
 * Evaluates registered button conditions once per TeleOp loop without per-frame allocations
 * and schedules the bound {@link Command} whenever a button transitions from released to pressed.
 */
public class CommandBindings {

    private static final class TriggerEntry {
        private final BooleanSupplier condition;
        private final Command command;
        private boolean wasActive;

        private TriggerEntry(BooleanSupplier condition, Command command) {
            this.condition = condition;
            this.command = command;
            this.wasActive = false;
        }

        private void syncInitialState() {
            wasActive = condition.getAsBoolean();
        }

        private void poll() {
            boolean active = condition.getAsBoolean();
            if (active && !wasActive) {
                Scheduler.schedule(command);
            }
            wasActive = active;
        }
    }

    private final List<TriggerEntry> entries = new ArrayList<>();
    private TriggerEntry[] compiledEntries = new TriggerEntry[0];

    /** Binds a command to be scheduled each time the given button condition is pressed. */
    public void onPress(BooleanSupplier buttonCondition, Command command) {
        entries.add(new TriggerEntry(buttonCondition, command));
        compiledEntries = entries.toArray(new TriggerEntry[0]);
    }

    /** Captures current button states right at match start so pre-held buttons do not misfire. */
    public void resetState() {
        for (TriggerEntry entry : compiledEntries) {
            entry.syncInitialState();
        }
    }

    /** Polls all button triggers and schedules newly triggered commands onto Ivy's Scheduler. */
    public void poll() {
        for (TriggerEntry entry : compiledEntries) {
            entry.poll();
        }
    }
}
