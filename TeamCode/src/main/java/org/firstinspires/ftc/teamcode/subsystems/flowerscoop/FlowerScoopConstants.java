package org.firstinspires.ftc.teamcode.subsystems.flowerscoop;

public final class FlowerScoopConstants {
    private FlowerScoopConstants() { }

    public static final String SERVO_NAME = "s3";
    public static final String MIRRORED_SERVO_NAME = "s03";

    // Positions are for s3 (right side), larger = higher. s03 (left side) is mirrored.
    public static final double RAISED_POSITION = 0.87;
    public static final double LOWERED_POSITION = 0.26;
    // How much higher the left side sits than the right: s03 = 1.0 - position - this.
    public static final double LEFT_RAISE = 0.03;
}
