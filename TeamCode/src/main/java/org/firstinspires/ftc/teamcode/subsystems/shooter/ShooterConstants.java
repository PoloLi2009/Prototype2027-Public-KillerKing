package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;

@Config
public final class ShooterConstants {
    private ShooterConstants() { }

    public static final String ENCODER_MOTOR_NAME = "00";
    public static final String FOLLOWER_MOTOR_NAME = "01";
    public static final DcMotor.RunMode MOTOR_RUN_MODE = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
    public static final DcMotor.ZeroPowerBehavior ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.FLOAT;
    public static final DcMotor.Direction ENCODER_MOTOR_DIRECTION = DcMotor.Direction.FORWARD;

    public static final double TICKS_PER_REVOLUTION = 28.0;
    // The encoder plugged into 01 is an independent sensor, not flywheel PID feedback.
    public static final String PORT01_ENCODER_KEY = "01 motor encoder";
    public static final double PORT01_ENCODER_TICKS_PER_REVOLUTION = 28.0;
    public static final double INITIAL_RPM = 3375;
    public static final double MIN_RPM = 0.0;
    public static final double MAX_RPM = 6000;
    public static final double RPM_STEP = 25;
    public static final double FINE_RPM_STEP = 5;

    // The PIDF gains are in ShooterDashboardConstants: every OpMode reads them from there.
    public static final double MANUAL_POWER_STEP = 0.01;
    public static final double INITIAL_MANUAL_POWER = 0.6075; // about 3500 RPM; not F * INITIAL_RPM, which is over full power now
    public static final double MIN_POWER = -0.1;
    public static final double MAX_POWER = 1.0;
    // First-order low-pass on the measured RPM, by time constant: each loop moves the filtered RPM by
    // dt / (FILTER_TIME_CONSTANT_SECONDS + dt) of the way to the raw reading, so the lag is the same at any
    // loop time. Longer smooths the readout but makes volleys worse (each ball's dip is seen later).
    public static final double FILTER_TIME_CONSTANT_SECONDS = 0.03;
    public static final double MIN_CONTROL_DT_SECONDS = 1e-4;
    // Distance-mode target shaping, separate from the encoder feedback filter.
    public static final double DISTANCE_TARGET_FILTER_SECONDS = 0.20;
    public static final double DISTANCE_TARGET_DEADBAND_RPM = 8;

    // Measured-speed status for telemetry; it does not gate TeleOp feeding.
    public static final double FEED_START_RPM = 70;
    public static final double DASHBOARD_PERIOD_SECONDS = 0.05;
    // FTC Dashboard (up to 0.6.0) has no y-axis setting: its Graph always fits the axis to the selected series.
    // These two constant series, selected together with the RPM ones, hold the axis at 0-6000. The top is
    // 5999 because the Graph adds one more grid step (2000) when the largest value is exactly on a grid line.
    public static final String GRAPH_AXIS_MIN_KEY = "AxisMinRPM";
    public static final String GRAPH_AXIS_MAX_KEY = "AxisMaxRPM";
    public static final double GRAPH_AXIS_MIN_RPM = 0;
    public static final double GRAPH_AXIS_MAX_RPM = 5999;

    // Shot log and 3Tips feed counter: a ball is counted when the filtered RPM
    // falls SHOT_DROP_RPM below its highest value of the last SHOT_WINDOW_SECONDS while under the target
    // by at least SHOT_BELOW_TARGET_RPM; it ends once the RPM is SHOT_REARM_RPM above the lowest point.
    // Shots more than VOLLEY_GAP_SECONDS apart start a new volley. Telemetry shows the last volley and
    // every shot goes to RobotLog (tag "Shooter").
    public static final double SHOT_DROP_RPM = 60;
    public static final double SHOT_BELOW_TARGET_RPM = 30;
    public static final double SHOT_WINDOW_SECONDS = 0.15;
    public static final double SHOT_REARM_RPM = 25;
    public static final double MIN_FEED_SHOT_INTERVAL_SECONDS = 0.09;
    public static final double VOLLEY_GAP_SECONDS = 0.8;
    public static final int SHOTS_SHOWN = 6;

    // Raw KillerKing shooting measurements: {distance cm, target RPM}.
    // Use at least two points, with strictly increasing distances. No fitted curve or RPM shift.
    public static double[][] shotPoints = {
            {82.8, 3375},
            {91, 3400},
            {101, 3425},
            {110.3, 3450},
            {119.7, 3475},
            {133, 3500},
            {146.3, 3525},
            {177.2, 3700},
            {210, 3875}
    };

    /* 82.8 3375
    *  91 3400
    *  101 3425
    *  110.3 3450
    *  119.7 3475
    *  133 3500
    *  146.3 3525
    *  177.2 3700
    *  210 3875
    *
    * *///12.24-1

    /*12.24-2
    * 75.6 3375
    * 83.9 3340
    * 89.6 3390
    * 99.4 3413
    * 112 3445
    * 121.7 3555
    *
    *
    * */

    public enum Gain {
        P(0.0001),
        I(0.00001),
        D(0.000001),
        F(0.000002);

        public final double step;

        Gain(double step) {
            this.step = step;
        }
    }
}
