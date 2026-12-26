package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.qualcomm.robotcore.hardware.DcMotor;

public final class IntakeConstants {
    private IntakeConstants() { }

    public static final String INTAKE_MOTOR_NAME = "03";
    public static final String FEED_MOTOR_NAME = "02";
    // 当前没有编码器线。以后接好并配置正确电机型号，再分别打开测速日志。
    public static final boolean INTAKE_ENCODER_CONNECTED = false;
    public static final boolean FEED_ENCODER_CONNECTED = false;
    public static final String LIFT_SERVO_NAME = "s0";
    public static final String MIRRORED_LIFT_SERVO_NAME = "s00";
    public static final DcMotor.RunMode MOTOR_RUN_MODE = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
    public static final DcMotor.ZeroPowerBehavior ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE;
    public static final DcMotor.Direction FEED_MOTOR_DIRECTION = DcMotor.Direction.REVERSE;

    // The intake stays at this one height in every OpMode: no raised / pickup positions any more
    // (2026-11-27; before: raised 0.70, pickup 0.53). Larger = higher. The TeleOp D-pad can still
    // nudge it by LIFT_STEP.
    public static final double LIFT_POSITION = 0.53;
    public static final double LIFT_STEP = 0.1;
    public static final double LIFT_MIN = 0.2;
    public static final double LIFT_MAX = 0.8;

    // Motor power magnitudes for intake/reverse and autonomous pickups.
    public static final double INTAKE_MOTOR_POWER = 1.0;
    public static final double FEED_MOTOR_POWER = 0.8;
    // 射球时分开设定：只降低 02 通道功率，03 Intake 维持原值。
    public static final double FIRE_FEED_MOTOR_POWER = 0.80;
    public static final double FIRE_INTAKE_MOTOR_POWER = 0.90;
    // Autonomous feed/transit motor powers (independent from TeleOp).
    public static final double AUTO_FEED_MOTOR_POWER = 0.65;
    public static final double AUTO_FIRE_FEED_MOTOR_POWER = 0.65;
    public static final double TRIGGER_DEADZONE = 0.01;
}
