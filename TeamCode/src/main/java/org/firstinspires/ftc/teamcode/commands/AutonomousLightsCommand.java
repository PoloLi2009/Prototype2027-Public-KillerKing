package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.hivelights.HiveLights;

import java.util.function.DoubleSupplier;

public final class AutonomousLightsCommand extends CommandBase {
    private final HiveLights lights;
    private final DoubleSupplier runtime;
    private double startedAt;

    public AutonomousLightsCommand(HiveLights lights, DoubleSupplier runtime) {
        this.lights = lights;
        this.runtime = runtime;
        addRequirements(lights);
    }

    @Override
    public void initialize() {
        startedAt = runtime.getAsDouble();
    }

    @Override
    public void execute() {
        lights.showAutonomous(runtime.getAsDouble() - startedAt);
    }

    @Override
    public void end(boolean interrupted) {
        lights.turnOff();
    }
}
