package org.firstinspires.ftc.teamcode.subsystems.hivelights;

public final class HiveLightsConstants {
    private HiveLightsConstants() { }

    public static final String FIRST_LIGHT_NAME = "s5";
    public static final String SECOND_LIGHT_NAME = "s05";
    public static final double MIN_GREEN_DISTANCE_CM = 90.0;
    public static final double MAX_GREEN_DISTANCE_CM = 160.0;

    // goBILDA 3118-0808-0002 FTC servo positions. Red is slightly above the off threshold.
    public static final double OFF_POSITION = 0.0;
    public static final double RED_POSITION = 0.28;
    public static final double ORANGE_POSITION = 0.333;
    public static final double YELLOW_POSITION = 0.388;
    public static final double SHOT_LOCK_PULSE_SECONDS = 0.12;
    public static final double SHOT_LOCK_PERIOD_SECONDS = 0.72;
    public static final double GREEN_POSITION = 0.50;
    public static final double BLUE_POSITION = 0.667;
    public static final double ALIGNMENT_FLASH_SECONDS = 0.30;
}
