package org.firstinspires.ftc.teamcode.subsystems.vision;

import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;

/** Camera/solver values from pengjinDaniel Overturn; mounting and field adapter for KillerKing. */
public final class VisionConstants {
    private VisionConstants() { }
    public static final String limelightName = "limelight";
    public static final int bluePipelineIndex = 0, redPipelineIndex = 1, pollRateHz = 50;
    public static final long maxResultAgeMs = 200, pipelineInitPollMs = 50;
    public static final double minimumTargetArea = 0.01;
    public static final int minimumBotposeTagCount = 2;
    public static final double hivePivotHeightInches = 43.9497007874;
    public static final double minimumHiveAimTiltDegrees = 5;
    public static final double maximumHiveTiltDegrees = 35, robotLevelToleranceDegrees = 10;

    // Source Vision's STABLE_ODOMETRY policy, independent of the firing command.
    public static final int calibrationFrames = 3;
    public static final double calibrationIntervalSeconds = 2.0;
    public static final double maxCalibrationSpeedCmPerSecond = 10;
    public static final double maxCalibrationTurnDegreesPerSecond = 5;
    public static final double positionDriftCm = 10, headingDriftDegrees = 15, aimDriftDegrees = 2;
    public static final double maxCorrectionSpreadCm = 3, maxCorrectionSpreadDegrees = 2;
    public static final double forcedRequestTimeoutSeconds = 1;
    public static final double dashboardPeriodSeconds = 0.05;

    // Web camera pose is measured relative to the floor below the rotating turret pivot, yaw = 0.
    public static final double turretCenterCameraYawDegrees = TurretConstants.CENTER_FACING_DEGREES;
    public static final double mapToPinpointYawDegrees = -90, fieldCenterInches = 72;
    public static final double turretPivotForwardInches = 0, turretPivotLeftInches = 0;
    public static final double historySeconds = 1.5, maxHistoryGapSeconds = 0.20;
    public static final double turretInitialSettleSeconds = 0.45, turretSampleSeconds = 0.02;
    public static final double maxTurretSpeedDegreesPerSecond = 90, maxTurretTrackingErrorDegrees = 5;
}
