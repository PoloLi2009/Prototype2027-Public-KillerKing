package org.firstinspires.ftc.teamcode.subsystems.vision;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;
import static org.firstinspires.ftc.teamcode.subsystems.vision.VisionPoseHistory.*;

/** Periodic 2-second Limelight calibration policy; strictly disabled while shooting. */
public final class VisionCalibration {
    private double lastAppliedTimestamp = Double.NaN;
    private double lastSuccess = Double.NEGATIVE_INFINITY;
    private double forcedAt = Double.NaN;
    private String status = "Waiting for corrected vision";
    private double positionErrorCm = Double.NaN, headingErrorDegrees = Double.NaN, aimErrorDegrees = Double.NaN;

    public void force(double now) { forcedAt = now; status = "Waiting for forced Limelight pose"; }
    public String getStatus() { return status; }
    public double getPositionErrorCm() { return positionErrorCm; }
    public double getHeadingErrorDegrees() { return headingErrorDegrees; }
    public double getAimErrorDegrees() { return aimErrorDegrees; }

    public Pose2D update(double now, Pose2D odometry, Pose2D visualNow, Vision.Observation frame,
                         double speedCmPerSecond, double turnDegreesPerSecond,
                         boolean firing, boolean feedingShot, Alliance alliance, CellCluster raisedCell) {
        if (Double.isFinite(forcedAt) && now - forcedAt > VisionConstants.forcedRequestTimeoutSeconds) {
            forcedAt = Double.NaN; status = "Forced calibration timed out: no usable frame";
        }
        boolean shooting = firing || feedingShot;
        if (frame == null || visualNow == null || odometry == null) {
            positionErrorCm = headingErrorDegrees = aimErrorDegrees = Double.NaN;
            if (shooting) {
                status = "Shooting: vision calibration strictly disabled";
            } else if (!Double.isFinite(forcedAt)) {
                status = "Waiting for corrected vision / odometry / turret history";
            }
            return null;
        }
        double dx = (x(visualNow) - x(odometry)) * 2.54, dy = (y(visualNow) - y(odometry)) * 2.54;
        double dh = wrap(heading(visualNow) - heading(odometry));
        CellCluster target = raisedCell != null ? raisedCell
                : CellCluster.forSide(alliance, y(odometry) < TurretConstants.SWITCH_Y_INCHES);
        double targetX = target.getTargetXInches(), targetY = target.getTargetYInches();
        // Compare both poses aiming at exactly the same CELL. The fixed turret-center yaw cancels.
        positionErrorCm = Math.hypot(dx, dy);
        headingErrorDegrees = dh;
        aimErrorDegrees = Math.abs(wrap(VisionMath.coordinateYawErrorDegrees(visualNow, targetX, targetY, 0)
                - VisionMath.coordinateYawErrorDegrees(odometry, targetX, targetY, 0)));
        if (shooting) {
            status = "Shooting: vision calibration strictly disabled";
            return null;
        }
        if (frame.timestamp == lastAppliedTimestamp) return null;
        if (Double.isFinite(forcedAt)) {
            forcedAt = Double.NaN;
            status = "Manual B: direct Limelight X/Y and chassis heading";
            return visualNow;
        }
        double elapsed = now - lastSuccess;
        if (elapsed < VisionConstants.calibrationIntervalSeconds) {
            status = String.format("Next periodic calibration in %.1f s",
                    Math.max(0.0, VisionConstants.calibrationIntervalSeconds - elapsed));
            return null;
        }
        status = "Periodic 2s: direct Limelight X/Y and chassis heading";
        return visualNow;
    }
    /** Called only after the Pinpoint device accepted a write. */
    public void markApplied(double now, double timestamp) { lastSuccess = now; lastAppliedTimestamp = timestamp; }
}
