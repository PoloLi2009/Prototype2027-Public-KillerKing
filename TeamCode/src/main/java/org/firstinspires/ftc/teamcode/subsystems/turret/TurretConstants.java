package org.firstinspires.ftc.teamcode.subsystems.turret;

public final class TurretConstants {
    private TurretConstants() { }

    public static final String FIRST_SERVO_NAME = "s2";
    public static final String SECOND_SERVO_NAME = "s01";
    public static final String ANALOG_INPUT_NAME = "turret_analog";
    public static final double CENTER_POSITION = 0.5;
    public static final double SERVO_TRAVEL_DEGREES = 320.0;
    public static final double MAX_OFFSET_DEGREES = SERVO_TRAVEL_DEGREES / 2.0;
    // Both servos decrease position when turning the turret counterclockwise.
    public static final double SERVO_DIRECTION = -1.0;
    // Measured analog feedback voltages at servo commanded positions 0.0 and 1.0.
    public static final double ANALOG_VOLTAGE_AT_POS_0 = 3.04;
    public static final double ANALOG_VOLTAGE_AT_POS_1 = 0.10;
    // Initial slew estimate for camera compensation. Tune from loaded turret travel.
    public static final double ESTIMATED_SPEED_DEGREES_PER_SECOND = 300.0;
    // Chassis-relative CCW degrees. The launcher points to the right at servo center.
    public static final double CENTER_FACING_DEGREES = -90.0;

    // Position-based side selection until Limelight identifies a raised CELL.
    public static final double SWITCH_Y_INCHES = 72.0;
    public static final double ON_TARGET_TOLERANCE_DEGREES = 5.0;
}
