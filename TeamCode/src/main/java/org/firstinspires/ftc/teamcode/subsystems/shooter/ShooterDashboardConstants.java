package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.config.Config;

@Config
public final class ShooterDashboardConstants {
    private ShooterDashboardConstants() { }

    public static double P = ShooterConstants.KP;
    public static double I = ShooterConstants.KI;
    public static double D = ShooterConstants.KD;
    public static double F = ShooterConstants.KF;
    public static double TARGET_RPM = ShooterConstants.INITIAL_RPM;

    public static final double TELEMETRY_INTERVAL_SECONDS = 0.05;
}
