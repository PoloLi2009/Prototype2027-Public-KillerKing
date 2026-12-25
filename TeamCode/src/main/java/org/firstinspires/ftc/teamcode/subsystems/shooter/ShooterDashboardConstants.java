package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants.Gain;

/**
 * The only flywheel PIDF gains: {@link Shooter} reads P / I / D / F every loop in every OpMode (match
 * TeleOps, autos, tuning), so change them here. An edit in the Dashboard, a gamepad step in Red / Blue
 * Tuning or a Shooter Auto Tuner import changes the same fields; it lasts, also across OpModes, until
 * the app restarts, which brings back the values below. Only Shooter Auto Tuner drives the flywheel
 * with other gains (its candidates), starting from the values at START.
 */
@Config
public final class ShooterDashboardConstants {
    private ShooterDashboardConstants() { }

    // Plain PIDF, nothing else (user, 2026-11-27: no voltage compensation, no KS term, no gated integral):
    // power = F * target + P * error + I * integral + D * derivative, clipped to MIN / MAX_POWER.
    // Shooter Auto Tuner, 2026-11-27 (13.42 -> 13.09 V, 20 ms loop): steady RPM = 6404 * power - 378,
    // time constant 1.12 s; F 0.000174 fits 3275-3600 RPM at 13.3 V. F 0.00018 is the same at about
    // 12.8 V, a usual match battery: without voltage compensation the whole volley moves with the
    // battery, in the volley simulation about +15 RPM at 13.3 V and -19 RPM at 12.2 V (trim with the
    // D-pad). The earlier simulated-dip recommendation was P 0.0014.
    // I 0: any I winds up on every ball's dip, so each ball of a volley comes out higher than the one
    // before (simulation: I 0.0003 / 0.0007 put ball 4 15 / 30 RPM above ball 1). D 0: it only
    // amplifies the +/-18 RPM encoder noise.
    // P 0.008 / F 0.00015 tuned live by the user on 2026-12-16 (the real-shot tuner gave 0.00175 / 0.00018).
    // Measured that day in Blue Tuning at target 3375, about 12.5 V running: holds 3366 RPM, standard
    // deviation about 14, 3450 at most while spinning up. With P 0.00225: F 0.0005 held 3814, F 0.00018 3368.
    // 2026-12-17: target is steady but both speed traces fluctuate 25-50 RPM at idle.
    // P 0.004 improved the reported behavior but output still moves between 0.6x and 0.7x.
    // Four Ball PIDF Tuner at 3375 RPM, two loaded trials per scored group.
    // Previous baseline (I 0.00005116, F 0.00020465) scored 79.82. P -20% scored 79.62.
    // Current defaults match the subsequent manual Dashboard settings.
    public static double P = 0.004;
    public static double I = 0.0;
    public static double D = 0.0;
    public static double F = 0.000145;

    /** Fixed target for Shooter PID and Shooter Dashboard Tuning; match OpModes set their own. */
    public static double TARGET_RPM = ShooterConstants.INITIAL_RPM;

    public static final double TELEMETRY_INTERVAL_SECONDS = 0.05;

    static void set(Gain gain, double value) {
        switch (gain) {
            case P: P = value; break;
            case I: I = value; break;
            case D: D = value; break;
            default: F = value; break;
        }
    }
}
