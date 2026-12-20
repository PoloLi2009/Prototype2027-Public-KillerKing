package org.firstinspires.ftc.teamcode.subsystems.vision;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;
import java.util.ArrayList;
import java.util.List;
import static org.firstinspires.ftc.teamcode.subsystems.vision.VisionPoseHistory.*;

/** Port of source Vision's three-frame STABLE_ODOMETRY correction policy. */
public final class VisionCalibration {
    private final List<Pose2D> deltas = new ArrayList<>();
    private double lastIdleTimestamp = Double.NaN, lastAppliedTimestamp = Double.NaN;
    private long lastIdleCapture;
    private double slowSince = Double.NaN, lastSuccess = Double.NEGATIVE_INFINITY;
    private double forcedAt = Double.NaN;
    private double postShotRequestedAt = Double.NaN;
    private boolean wasFiring, wasFeedingShot;
    private String status = "Waiting for corrected vision";
    private double positionErrorCm = Double.NaN, headingErrorDegrees = Double.NaN, aimErrorDegrees = Double.NaN;

    public void force(double now) { forcedAt = now; status = "Waiting for forced Limelight pose"; }
    public String getStatus() { return status; }
    public double getPositionErrorCm() { return positionErrorCm; }
    public double getHeadingErrorDegrees() { return headingErrorDegrees; }
    public double getAimErrorDegrees() { return aimErrorDegrees; }

    public Pose2D update(double now, Pose2D odometry, Pose2D visualNow, Vision.Observation frame,
                         double speedCmPerSecond, double turnDegreesPerSecond,
                         boolean firing, boolean feedingShot, boolean blue) {
        if (feedingShot) {
            postShotRequestedAt = Double.NaN;
        } else if (wasFeedingShot) {
            postShotRequestedAt = now;
        }
        wasFeedingShot = feedingShot;
        if (firing && !wasFiring) {
            postShotRequestedAt = Double.NaN;
        }
        wasFiring = firing;
        boolean slow = Double.isFinite(speedCmPerSecond) && Double.isFinite(turnDegreesPerSecond)
                && Math.abs(speedCmPerSecond) <= VisionConstants.maxCalibrationSpeedCmPerSecond
                && Math.abs(turnDegreesPerSecond) <= VisionConstants.maxCalibrationTurnDegreesPerSecond;
        if (!slow) { slowSince = Double.NaN; deltas.clear(); }
        else if (!Double.isFinite(slowSince)) slowSince = now;
        if (Double.isFinite(forcedAt) && now - forcedAt > VisionConstants.forcedRequestTimeoutSeconds) {
            forcedAt = Double.NaN; status = "Forced calibration timed out: no usable frame";
        }
        if (Double.isFinite(postShotRequestedAt) && now - postShotRequestedAt > VisionConstants.forcedRequestTimeoutSeconds) {
            postShotRequestedAt = Double.NaN; status = "Post-shot calibration timed out: no usable frame";
        }
        if (frame == null || visualNow == null || odometry == null) {
            positionErrorCm = headingErrorDegrees = aimErrorDegrees = Double.NaN;
            deltas.clear();
            if (!Double.isFinite(forcedAt)) {
                if (firing) status = feedingShot ? "RT firing: vision calibration paused" : "RT held: idle calibration paused";
                else if (Double.isFinite(postShotRequestedAt)) status = "Post-shot: waiting for usable Limelight pose";
                else status = "Waiting for corrected vision / odometry / turret history";
            }
            return null;
        }
        double dx = (x(visualNow) - x(odometry)) * 2.54, dy = (y(visualNow) - y(odometry)) * 2.54;
        double dh = wrap(heading(visualNow) - heading(odometry));
        double targetX = blue ? TurretConstants.BLUE_TARGET_X_INCHES : TurretConstants.RED_TARGET_X_INCHES;
        double targetY = y(odometry) < TurretConstants.SWITCH_Y_INCHES
                ? TurretConstants.LOW_TARGET_Y_INCHES : TurretConstants.HIGH_TARGET_Y_INCHES;
        // Compare both poses aiming at exactly the same CELL. The fixed turret-center yaw cancels.
        positionErrorCm = Math.hypot(dx, dy);
        headingErrorDegrees = dh;
        aimErrorDegrees = Math.abs(wrap(VisionMath.coordinateYawErrorDegrees(visualNow, targetX, targetY, 0)
                - VisionMath.coordinateYawErrorDegrees(odometry, targetX, targetY, 0)));
        if (frame.timestamp == lastAppliedTimestamp) return null;
        if (Double.isFinite(forcedAt)) {
            forcedAt = Double.NaN; postShotRequestedAt = Double.NaN; deltas.clear();
            status = "Manual B: direct Limelight X/Y and chassis heading";
            return visualNow;
        }
        if (firing) {
            deltas.clear();
            status = feedingShot ? "RT firing: vision calibration paused" : "RT held: idle calibration paused";
            return null;
        }
        if (Double.isFinite(postShotRequestedAt)) {
            postShotRequestedAt = Double.NaN; deltas.clear();
            status = "Post-shot: direct Limelight X/Y and chassis heading";
            return visualNow;
        }
        if (!slow || frame.captureNanos / 1e9 < slowSince) {
            deltas.clear(); status = "Waiting for a frame captured at low speed"; return null;
        }
        if (frame.timestamp == lastIdleTimestamp) return null;
        if (frame.timestamp < lastIdleTimestamp || frame.captureNanos - lastIdleCapture > VisionConstants.maxResultAgeMs * 1_000_000L) deltas.clear();
        lastIdleTimestamp = frame.timestamp; lastIdleCapture = frame.captureNanos;
        boolean needCorrection = positionErrorCm > VisionConstants.positionDriftCm + 1e-9
                || Math.abs(headingErrorDegrees) > VisionConstants.headingDriftDegrees + 1e-9
                || aimErrorDegrees > VisionConstants.aimDriftDegrees + 1e-9;
        if (!needCorrection) {
            deltas.clear(); status = "Vision and Pinpoint agree within correction thresholds"; return null;
        }
        // Deltas are stored as inches/degrees; compare all samples using circular heading differences.
        Pose2D delta = pose(dx / 2.54, dy / 2.54, dh);
        for (Pose2D previous : deltas) {
            if (Math.hypot(x(delta) - x(previous), y(delta) - y(previous)) * 2.54 > VisionConstants.maxCorrectionSpreadCm + 1e-9
                    || Math.abs(wrap(heading(delta) - heading(previous))) > VisionConstants.maxCorrectionSpreadDegrees + 1e-9) {
                deltas.clear(); break;
            }
        }
        if (deltas.size() == VisionConstants.calibrationFrames) deltas.remove(0);
        deltas.add(delta);
        status = "Confirming Overturn correction: " + deltas.size() + "/" + VisionConstants.calibrationFrames;
        if (deltas.size() < VisionConstants.calibrationFrames || now - lastSuccess < VisionConstants.calibrationIntervalSeconds) return null;
        double sx = 0, sy = 0, sh = 0;
        for (Pose2D d : deltas) { sx += x(d); sy += y(d); sh += wrap(heading(d) - dh); }
        int n = deltas.size(); deltas.clear();
        status = "Applied confirmed Overturn correction";
        return pose(x(odometry) + sx / n, y(odometry) + sy / n, heading(odometry) + dh + sh / n);
    }
    /** Called only after the Pinpoint device accepted a write. */
    public void markApplied(double now, double timestamp) { lastSuccess = now; lastAppliedTimestamp = timestamp; }
}
