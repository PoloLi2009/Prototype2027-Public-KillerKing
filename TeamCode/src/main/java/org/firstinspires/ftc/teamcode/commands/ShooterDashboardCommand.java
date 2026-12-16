package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterDashboardConstants;

import java.util.function.DoubleSupplier;

public final class ShooterDashboardCommand extends CommandBase {
    private final Shooter shooter;
    private final DoubleSupplier runtime;
    private boolean configurationValid = true;

    public ShooterDashboardCommand(Shooter shooter, DoubleSupplier runtime) {
        this.shooter = shooter;
        this.runtime = runtime;
        addRequirements(shooter);
    }

    @Override
    public void initialize() {
        shooter.startControl(runtime.getAsDouble());
    }

    @Override
    public void execute() {
        double rpm = ShooterDashboardConstants.TARGET_RPM;
        boolean rpmValid = Double.isFinite(rpm) && rpm >= 0;
        if (rpmValid) {
            shooter.setTargetRpm(rpm);
        }
        shooter.updateControl(runtime.getAsDouble(), Double.NaN);   // reads P / I / D / F itself
        configurationValid = rpmValid && shooter.areGainsValid();
    }

    public boolean isConfigurationValid() {
        return configurationValid;
    }

    @Override
    public void end(boolean interrupted) {
        shooter.stop();
    }
}
