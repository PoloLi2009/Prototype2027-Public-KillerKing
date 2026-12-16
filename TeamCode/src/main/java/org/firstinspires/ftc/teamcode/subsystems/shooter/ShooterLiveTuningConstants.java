package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.config.Config;

/** Configure during INIT. Each tuning session snapshots its settings at START. */
@Config
public final class ShooterLiveTuningConstants {
    private ShooterLiveTuningConstants() { }
    public static double TARGET_RPM = ShooterConstants.INITIAL_RPM;
    public static double BASE_P = ShooterConstants.KP;
    public static double BASE_F = ShooterConstants.KF;
    public static double FEED_SECONDS = 1.20;
    public static double RECOVERY_SECONDS = 1.00;
    public static int MIN_VOLLEYS_PER_CANDIDATE = 2;
    public static double MIN_LOAD_DROP_RPM = 60;
    public static double MAX_OVERSHOOT_RPM = 80;
    public static final double READY_TOLERANCE_RPM = 50;
    public static final double READY_SECONDS = 0.25;
    public static final double READY_TIMEOUT_SECONDS = 5;
    public static final double RECOVERED_HOLD_SECONDS = 0.15;
    public static final double MAX_SAMPLE_GAP_SECONDS = 0.20;
    public static final double BASELINE_IMPROVEMENT_FRACTION = 0.05;
    public static final long LOOP_SLEEP_MS = 20;
    public static final double TELEMETRY_SECONDS = 0.05;
}
