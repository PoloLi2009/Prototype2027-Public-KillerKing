package org.firstinspires.ftc.teamcode.commands;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.arcrobotics.ftclib.command.CommandBase;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants;
import java.util.function.DoubleSupplier;

/** Publishes cached RPM measurements without taking control of the shooter subsystem. */
public final class ShooterTelemetryCommand extends CommandBase {
    private final Shooter shooter;
    private final DoubleSupplier runtime;
    private double nextPublish;

    public ShooterTelemetryCommand(Shooter shooter, DoubleSupplier runtime) {
        this.shooter = shooter;
        this.runtime = runtime;
    }

    @Override public void initialize() { nextPublish = 0; }

    @Override public void execute() {
        double now = runtime.getAsDouble();
        if (now < nextPublish) return;
        nextPublish = now + ShooterConstants.DASHBOARD_PERIOD_SECONDS;
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("TargetRPM", shooter.getTargetRpm());
        packet.put("RequestedRPM", shooter.getRequestedRpm());
        packet.put("RPM", shooter.getFilteredRpm());
        packet.put("RawRPM", shooter.getLastRawRpm());
        addPort01Encoder(packet, shooter);
        packet.put("ErrorRPM", shooter.getTargetRpm() - shooter.getFilteredRpm());
        packet.put("Output", shooter.getPower());
        packet.put(ShooterConstants.GRAPH_AXIS_MIN_KEY, ShooterConstants.GRAPH_AXIS_MIN_RPM);
        packet.put(ShooterConstants.GRAPH_AXIS_MAX_KEY, ShooterConstants.GRAPH_AXIS_MAX_RPM);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }
    /** Same sample for the raw port value and the optional, separately calibrated RPM conversion. */
    public static void addPort01Encoder(TelemetryPacket packet, Shooter shooter) {
        double ticksPerSecond = shooter.readPort01EncoderVelocity();
        packet.put(ShooterConstants.PORT01_ENCODER_KEY, ticksPerSecond);
        packet.put(ShooterConstants.PORT01_ENCODER_KEY + " RPM",
                ticksPerSecond * 60.0 / ShooterConstants.PORT01_ENCODER_TICKS_PER_REVOLUTION);
    }

}
