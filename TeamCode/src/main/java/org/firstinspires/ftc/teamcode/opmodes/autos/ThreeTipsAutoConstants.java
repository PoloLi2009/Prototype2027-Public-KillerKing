package org.firstinspires.ftc.teamcode.opmodes.autos;

/** Shared three-tip timing settings and the 3.0 shot RPM, independent of the two-tip routines. */
final class ThreeTipsAutoConstants {
    private ThreeTipsAutoConstants() { }
    static final double FIELD_SIZE_INCHES = 141.5;
    static final double PRELOAD_SHOT_RPM = 3275;
    static final double GARDEN_SHOT_RPM = 3175;
    static final double FAR_FLOWER_SHOT_RPM = 3225;
    static final double NEAR_FLOWER_SHOT_RPM = 3175;
    static final double RPM_TOLERANCE = 100;
    static final long VOLLEY_MS = 1000;
    static final double FAR_SCOOP_BACKOFF_INCHES = 10.0 / 2.54;
    static final double FAR_SCOOP_BACKOFF_SPEED = 20;
    static final double FAR_SCOOP_BACKOFF_TIMEOUT_SECONDS = 2.0;
    static final double FAR_SCOOP_LOWER_SECONDS = 0.10;
    // One-path park (Auto4.0): ends at the goal, when pinned this long, or after the timeout.
    static final double PARK_STALL_SECONDS = 0.5;
    static final double PARK_TIMEOUT_SECONDS = 5.0;
}
