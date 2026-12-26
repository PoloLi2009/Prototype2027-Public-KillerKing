package org.firstinspires.ftc.teamcode.subsystems.vision;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;
import java.util.ArrayList;
import java.util.List;
import static org.firstinspires.ftc.teamcode.subsystems.vision.VisionPoseHistory.*;

/** Public's confirmed-drift calibration without a chassis-speed gate; disabled while shooting. */
public final class VisionCalibration {
    private static final double DRIFT_ROUNDING_TOLERANCE = 1e-9;
    private static final class CalibrationDelta {
        final double xCm, yCm, headingDegrees;
        CalibrationDelta(double xCm, double yCm, double headingDegrees) {
            this.xCm = xCm; this.yCm = yCm; this.headingDegrees = headingDegrees;
        }
    }
    private final List<CalibrationDelta> deltas = new ArrayList<>(VisionConstants.calibrationFrames);
    private double lastAppliedTimestamp = Double.NaN;
    private double lastFrameTimestamp = Double.NaN, lastFrameTime;
    private double lastSuccess = Double.NEGATIVE_INFINITY;
    private double forcedAt = Double.NaN;
    private String status = "Waiting for corrected vision";
    private double positionErrorCm = Double.NaN, headingErrorDegrees = Double.NaN, aimErrorDegrees = Double.NaN;
    private final boolean confirmInitial;

    public VisionCalibration() { this(false); }

    VisionCalibration(boolean confirmInitial) {
        this.confirmInitial = confirmInitial;
    }

    void clearConfirmation() { deltas.clear(); }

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
            deltas.clear();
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
            deltas.clear();
            status = "Shooting: vision calibration strictly disabled";
            return null;
        }
        if (frame.timestamp == lastAppliedTimestamp) return null;
        if (Double.isFinite(forcedAt)) {
            forcedAt = Double.NaN;
            deltas.clear();
            status = "Manual B: direct Limelight X/Y and chassis heading";
            return visualNow;
        }
        if (!Double.isFinite(frame.timestamp) || frame.timestamp == lastFrameTimestamp) return null;
        if (frame.timestamp < lastFrameTimestamp
                || now - lastFrameTime > VisionConstants.maxResultAgeMs / 1000.0) {
            deltas.clear();
        }
        lastFrameTimestamp = frame.timestamp;
        lastFrameTime = now;
        // Match Public's first visual initialization, then require confirmed drift for later writes.
        boolean initial = !Double.isFinite(lastSuccess);
        if (initial && !confirmInitial) {
            status = "Initialized from first corrected frame";
            return visualNow;
        }
        boolean needCorrection = (initial && (positionErrorCm > 2 || Math.abs(dh) > 1))
                || positionErrorCm > VisionConstants.positionDriftCm + DRIFT_ROUNDING_TOLERANCE
                || Math.abs(dh) > VisionConstants.headingDriftDegrees + DRIFT_ROUNDING_TOLERANCE
                || aimErrorDegrees > VisionConstants.aimDriftDegrees + DRIFT_ROUNDING_TOLERANCE;
        if (!needCorrection) {
            deltas.clear();
            status = "Vision and Pinpoint agree within correction thresholds";
            return null;
        }
        CalibrationDelta latest = new CalibrationDelta(dx, dy, dh);
        if (deltas.size() == VisionConstants.calibrationFrames) deltas.remove(0);
        deltas.add(latest);
        double positionSpread = 0, headingSpread = 0;
        for (int i = 0; i < deltas.size(); i++) {
            CalibrationDelta a = deltas.get(i);
            for (int j = 0; j < i; j++) {
                CalibrationDelta b = deltas.get(j);
                positionSpread = Math.max(positionSpread, Math.hypot(a.xCm - b.xCm, a.yCm - b.yCm));
                headingSpread = Math.max(headingSpread, Math.abs(wrap(a.headingDegrees - b.headingDegrees)));
            }
        }
        if (positionSpread > VisionConstants.maxCorrectionSpreadCm + DRIFT_ROUNDING_TOLERANCE
                || headingSpread > VisionConstants.maxCorrectionSpreadDegrees + DRIFT_ROUNDING_TOLERANCE) {
            deltas.clear();
            deltas.add(latest);
            status = "Vision correction changed; restarting frame confirmation";
            return null;
        }
        if (deltas.size() < VisionConstants.calibrationFrames) {
            status = String.format("Waiting for consistent vision frames %d/%d",
                    deltas.size(), VisionConstants.calibrationFrames);
            return null;
        }
        if (now - lastSuccess < VisionConstants.calibrationIntervalSeconds) {
            status = "Vision correction cooldown";
            return null;
        }
        double xSum = 0, ySum = 0, headingOffsetSum = 0;
        for (CalibrationDelta delta : deltas) {
            xSum += delta.xCm;
            ySum += delta.yCm;
            headingOffsetSum += wrap(delta.headingDegrees - latest.headingDegrees);
        }
        int count = deltas.size();
        Pose2D corrected = pose(x(odometry) + xSum / count / 2.54,
                y(odometry) + ySum / count / 2.54,
                heading(odometry) + latest.headingDegrees + headingOffsetSum / count);
        deltas.clear();
        status = "Confirmed vision drift: applying averaged X/Y and chassis heading";
        return corrected;
    }
    /** Called only after the Pinpoint device accepted a write. */
    public void markApplied(double now, double timestamp) {
        lastSuccess = now; lastAppliedTimestamp = timestamp; deltas.clear();
    }
}
