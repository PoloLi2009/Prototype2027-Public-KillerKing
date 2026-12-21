package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.gate.GateConstants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public final class FeedCommand extends CommandBase {
    private final Intake intake;
    private final Gate gate;
    private final Gamepad gamepad;
    private final DoubleSupplier runtime;
    private final BooleanSupplier shotLocked;
    private final DoubleSupplier fireFeedPower;
    private double gateOpenedAt;
    private boolean waitForRtRelease;
    private boolean wasFiring;
    private boolean feedingShot;
    private boolean wasIntaking;

    public FeedCommand(Intake intake, Gate gate, Gamepad gamepad, DoubleSupplier runtime,
                       BooleanSupplier shotLocked) {
        this(intake, gate, gamepad, runtime, shotLocked, IntakeConstants.FIRE_FEED_MOTOR_POWER);
    }

    public FeedCommand(Intake intake, Gate gate, Gamepad gamepad, DoubleSupplier runtime,
                       BooleanSupplier shotLocked, double fireFeedPower) {
        this(intake, gate, gamepad, runtime, shotLocked, () -> fireFeedPower);
    }

    public FeedCommand(Intake intake, Gate gate, Gamepad gamepad, DoubleSupplier runtime,
                       BooleanSupplier shotLocked, DoubleSupplier fireFeedPower) {
        this.intake = intake;
        this.gate = gate;
        this.gamepad = gamepad;
        this.runtime = runtime;
        this.shotLocked = shotLocked;
        this.fireFeedPower = fireFeedPower;
        addRequirements(intake, gate);
    }

    @Override
    public void initialize() {
        wasFiring = false;
        feedingShot = false;
        wasIntaking = false;
        waitForRtRelease = false;
    }

    @Override
    public void execute() {
        double now = runtime.getAsDouble();
        boolean locked = shotLocked.getAsBoolean();
        boolean rtDown = gamepad.right_trigger > IntakeConstants.TRIGGER_DEADZONE;
        if (locked) {
            waitForRtRelease = rtDown;
        } else if (!rtDown) {
            waitForRtRelease = false;
        }
        boolean firing = rtDown && !locked && !waitForRtRelease;
        boolean intaking = gamepad.left_trigger > IntakeConstants.TRIGGER_DEADZONE;
        if (firing && !wasFiring) {
            gateOpenedAt = now;
            gate.setOpen(true);
        } else if ((locked && gate.isOpen()) || (!firing && intaking && (!wasIntaking || wasFiring))) {
            gate.setOpen(false);
        }

        int direction = 0;
        double intakePower = IntakeConstants.INTAKE_MOTOR_POWER;
        double feedPower = IntakeConstants.FEED_MOTOR_POWER;
        if (firing) {
            intakePower = IntakeConstants.FIRE_INTAKE_MOTOR_POWER;
            feedPower = fireFeedPower.getAsDouble();
            // Only the mechanical gate opening time remains; vision and RPM never gate feeding.
            if (now - gateOpenedAt >= GateConstants.PRE_OPEN_SECONDS) direction = 1;
        } else if (intaking) {
            direction = 1;
        } else if (gamepad.left_bumper) {
            direction = -1;
        }
        intake.setPowers(direction * intakePower, direction * feedPower);
        feedingShot = firing && direction > 0;
        wasFiring = firing;
        wasIntaking = intaking;
    }

    public boolean isFeedingShot() {
        return feedingShot;
    }

    @Override
    public void end(boolean interrupted) {
        feedingShot = false;
        intake.stop();
    }
}
