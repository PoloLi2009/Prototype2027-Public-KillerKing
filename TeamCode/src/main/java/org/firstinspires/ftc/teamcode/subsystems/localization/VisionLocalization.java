package org.firstinspires.ftc.teamcode.subsystems.localization;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.arcrobotics.ftclib.geometry.Translation2d;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.subsystems.localization.fusion.PoseHistory;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveFlatPoseSolver;
import org.firstinspires.ftc.teamcode.subsystems.vision.LimelightVision;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionConstants;

/** Resolves HIVE observations in the shared field frame and confirms odometry corrections. */
public final class VisionLocalization extends SubsystemBase {
    public enum HiveMotionState {
        STILL, TILTING_TO_OTHER_SIDE, UNKNOWN
    }

    /**
     * Raw Pinpoint to field: the raw position is rotated by {@link #rotation}, then shifted by
     * {@link #translation}; the field heading is the raw heading plus {@link #rotation}.
     */
    public static final class FieldAlignment {
        public final Rotation2d rotation;
        public final Translation2d translation;

        FieldAlignment(Rotation2d rotation, Translation2d translation) {
            this.rotation = rotation;
            this.translation = translation;
        }
    }

    private static final double HIVE_MOTION_WINDOW_SECONDS = 0.15;
    private static final double HIVE_STILL_CHANGE_DEGREES = 1.0;
    private static final double HIVE_MOTION_CHANGE_DEGREES = 3.0;
    private static final double HIVE_MIN_SIDE_DEGREES = 3.0;
    private static final Pose2d NO_ODOMETRY_MOTION = new Pose2d();

    private final PoseHistory history = new PoseHistory();
    private boolean hasOdometryHistory;
    private Pose2d correctedVision;
    private String status = "Waiting for qualifying vision frame";
    private double tilt = Double.NaN;
    private double motionWindowStart = Double.NaN;
    private double motionWindowTilt;
    private double motionWindowMin;
    private double motionWindowMax;
    private double stableHiveSide;
    private HiveMotionState hiveMotionState = HiveMotionState.UNKNOWN;
    private double lastFrameTime = Double.NEGATIVE_INFINITY;
    private double lastAlignmentTime = Double.NaN;
    private double lastUpdateTime = Double.NaN;
    private double turretReadyTime = Double.NaN;
    private double lastPositionErrorMeters = Double.NaN;
    private double forcedAlignmentRequestTime = Double.NaN;
    private String forcedAlignmentStatus = "Not requested";
    private PoseHistory.Sample lastQualifiedSample;
    private boolean firing;
    private boolean buttonAlignmentApplied;
    private boolean lastFrameStill;
    private boolean headingCalibrated;
    private final Translation2d[] stableVisionPositions =
            new Translation2d[VisionLocalizationConstants.MIN_ALIGNMENT_FRAMES];
    private final Pose2d[] stableOdometry = new Pose2d[VisionLocalizationConstants.MIN_ALIGNMENT_FRAMES];
    private final double[] stableHeadingErrors = new double[VisionLocalizationConstants.MIN_ALIGNMENT_FRAMES];
    private double stationarySince = Double.NaN;
    private boolean stationaryAligned;
    private double shotAlignmentRequestTime = Double.NaN;
    private String shotAlignmentStatus = "Not requested";
    private int alignmentFrames;
    private int lastPipeline = -1;
    private int accepted;
    private int rejected;

    /**
     * Returns a new raw-Pinpoint-to-field alignment when vision corrects odometry, else null. The
     * stationary correction averages five stable X/Y and heading measurements. RT and B directly
     * overwrite X/Y and heading from a qualified exposure, independently of feeding.
     */
    public FieldAlignment update(double now, Pose2d odometry, Pose2D currentFieldPose, double turretClockwiseDegrees,
                         double turretTrackingErrorDegrees, LimelightVision.Frame frame) {
        return update(now, odometry, currentFieldPose, turretClockwiseDegrees,
                turretTrackingErrorDegrees, frame, Double.NaN, Double.NaN);
    }

    public FieldAlignment update(double now, Pose2d odometry, Pose2D currentFieldPose,
                                 double turretClockwiseDegrees, double turretTrackingErrorDegrees,
                                 LimelightVision.Frame frame, double speedMetersPerSecond,
                                 double turnDegreesPerSecond) {
        return update(now, odometry, currentFieldPose, turretClockwiseDegrees, turretTrackingErrorDegrees,
                frame, speedMetersPerSecond, turnDegreesPerSecond, false);
    }

    public FieldAlignment update(double now, Pose2d odometry, Pose2D currentFieldPose,
                                 double turretClockwiseDegrees, double turretTrackingErrorDegrees,
                                 LimelightVision.Frame frame, double speedMetersPerSecond,
                                 double turnDegreesPerSecond, boolean firing) {
        lastUpdateTime = now;
        this.firing = firing;
        buttonAlignmentApplied = false;
        updateMotionState(now, odometry != null, speedMetersPerSecond, turnDegreesPerSecond);
        if (now - lastFrameTime > VisionLocalizationConstants.MAX_FRAME_GAP_SECONDS) {
            resetAlignmentConfirmation();
        }
        boolean hasOdometry = odometry != null && currentFieldPose != null;
        if (hasOdometry != hasOdometryHistory) {
            history.clear();
            lastQualifiedSample = null;
            resetAlignmentConfirmation();
            hasOdometryHistory = hasOdometry;
        }
        // Without Pinpoint, keep real turret samples for the independent visual estimate.
        recordSample(now, hasOdometry ? odometry : NO_ODOMETRY_MOTION,
                turretClockwiseDegrees, turretTrackingErrorDegrees);
        // The alignment in use, recovered from this loop's raw and field poses.
        Rotation2d rotation = hasOdometry
                ? new Rotation2d(currentFieldPose.getHeading(AngleUnit.RADIANS)).minus(odometry.getRotation())
                : null;
        PoseHistory.Sample past = readObservation(frame, rotation);
        expireForcedAlignment(now);
        // A button can use the latest qualified result even if no camera frame arrived this loop.
        // Matching the capture time prevents falling back behind a newer rejected observation.
        if (past == null && hasOdometry && frame != null && lastQualifiedSample != null
                && frame.approximateCaptureNanos / 1e9 == lastQualifiedSample.time
                && now >= lastQualifiedSample.time
                && (now - lastQualifiedSample.time) * 1000 <= VisionConstants.maxFrameAgeMs
                && (Double.isFinite(shotAlignmentRequestTime) || Double.isFinite(forcedAlignmentRequestTime))) {
            past = lastQualifiedSample;
        }
        if (!hasOdometry || past == null) {
            return null;
        }

        // Compare positions at exposure so motion during camera latency does not become a correction.
        Translation2d offset = offsetAt(past, rotation);
        Translation2d currentOffset = new Translation2d(currentFieldPose.getX(DistanceUnit.METER),
                currentFieldPose.getY(DistanceUnit.METER)).minus(odometry.getTranslation().rotateBy(rotation));
        lastPositionErrorMeters = offset.getDistance(currentOffset);
        if (Double.isFinite(shotAlignmentRequestTime)) {
            shotAlignmentRequestTime = Double.NaN;
            shotAlignmentStatus = "Applied X/Y and heading while shooting";
            return directAlignment(past, "Pinpoint X/Y and heading overwritten for RT");
        }
        if (Double.isFinite(forcedAlignmentRequestTime)) {
            forcedAlignmentRequestTime = Double.NaN;
            forcedAlignmentStatus = "Applied X/Y and heading directly";
            return directAlignment(past, "Pinpoint X/Y and heading forced to Limelight");
        }
        if (firing) {
            resetAlignmentConfirmation();
            status = "RT held: no automatic heading correction";
            return null;
        }
        if (!Double.isFinite(stationarySince)
                || past.time - stationarySince < VisionLocalizationConstants.STATIONARY_SETTLE_SECONDS) {
            status = "Waiting for stationary Pinpoint speed";
            return null;
        }
        if (stationaryAligned) {
            status = "Aligned at this stop; waiting for movement or RT";
            return null;
        }
        return stationaryAlignment(past);
    }

    private void updateMotionState(double now, boolean hasOdometry, double speed, double turn) {
        boolean stationary = hasOdometry && Double.isFinite(speed) && Double.isFinite(turn)
                && Math.abs(speed) <= VisionLocalizationConstants.STATIONARY_MAX_SPEED_METERS_PER_SECOND
                && Math.abs(turn) <= VisionLocalizationConstants.STATIONARY_MAX_TURN_DEGREES_PER_SECOND;
        if (!stationary) {
            stationarySince = Double.NaN;
            stationaryAligned = false;
            resetAlignmentConfirmation();
        } else if (!Double.isFinite(stationarySince)) {
            stationarySince = now;
        }
    }

    /** RT requests one correction in parallel with firing, until a frame arrives or RT is released. */
    public void requestShotAlignment(double now) {
        if (Double.isFinite(forcedAlignmentRequestTime)) {
            forcedAlignmentRequestTime = Double.NaN;
            forcedAlignmentStatus = "Superseded by RT alignment";
        }
        shotAlignmentRequestTime = now;
        shotAlignmentStatus = "Shooting; waiting for valid Limelight (no feed delay)";
    }

    public void cancelShotAlignment() {
        if (Double.isFinite(shotAlignmentRequestTime)) {
            shotAlignmentStatus = "Cancelled: RT released";
        }
        shotAlignmentRequestTime = Double.NaN;
    }

    /** B overwrites the full chassis pose using the first qualified current result. */
    public void requestForcedAlignment(double now) {
        if (Double.isFinite(shotAlignmentRequestTime)) {
            shotAlignmentRequestTime = Double.NaN;
            shotAlignmentStatus = "Superseded by manual B alignment";
        }
        forcedAlignmentRequestTime = now;
        forcedAlignmentStatus = "Waiting for valid Limelight frame";
    }

    private FieldAlignment directAlignment(PoseHistory.Sample past, String newStatus) {
        Rotation2d rotation = correctedVision.getRotation().minus(past.odometry.getRotation());
        headingCalibrated = true;
        stationaryAligned = true;
        buttonAlignmentApplied = true;
        return applyAlignment(past, new FieldAlignment(rotation, offsetAt(past, rotation)), newStatus);
    }

    public boolean hasPendingButtonAlignment() {
        return Double.isFinite(shotAlignmentRequestTime) || Double.isFinite(forcedAlignmentRequestTime);
    }

    public boolean wasButtonAlignmentApplied() {
        return buttonAlignmentApplied;
    }

    /**
     * Call after the odometry device was rewritten with an alignment from {@link #update}: the raw pose
     * jumped, so the stored history no longer matches it. This legacy clear-only hook is retained;
     * callers with a known transform use the overload below to preserve exposure history.
     */
    public void onOdometryRewritten() {
        history.clear();
        lastQualifiedSample = null;
        resetAlignmentConfirmation();
    }

    /** Rebase every exposure sample, so an old camera frame cannot apply the same correction twice. */
    public void onOdometryRewritten(FieldAlignment alignment) {
        history.transformOdometry(alignment.rotation, alignment.translation);
        if (lastQualifiedSample != null) {
            lastQualifiedSample = history.sample(lastQualifiedSample.time);
        }
        resetAlignmentConfirmation();
    }

    private void expireForcedAlignment(double now) {
        if (!Double.isFinite(forcedAlignmentRequestTime)) {
            return;
        }
        double age = now - forcedAlignmentRequestTime;
        if (age > VisionLocalizationConstants.FORCED_ALIGNMENT_TIMEOUT_SECONDS) {
            forcedAlignmentRequestTime = Double.NaN;
            forcedAlignmentStatus = "Timed out: no valid Limelight frame";
        }
    }

    /** Translation that puts the raw pose at {@code past} on the vision pose, for {@code rotation}. */
    private Translation2d offsetAt(PoseHistory.Sample past, Rotation2d rotation) {
        return correctedVision.getTranslation().minus(past.odometry.getTranslation().rotateBy(rotation));
    }

    private FieldAlignment applyAlignment(PoseHistory.Sample past, FieldAlignment alignment, String newStatus) {
        resetAlignmentConfirmation();
        lastAlignmentTime = past.time;
        accepted++;
        status = newStatus;
        return alignment;
    }

    private void recordSample(double now, Pose2d odometry, double turretClockwiseDegrees,
                              double turretTrackingErrorDegrees) {
        if (!Double.isFinite(turretReadyTime)) {
            turretReadyTime = now + VisionLocalizationConstants.TURRET_INITIAL_SETTLE_SECONDS;
        }
        history.add(now, odometry, turretClockwiseDegrees, turretTrackingErrorDegrees);
    }

    /**
     * Validates a new frame and stores its field pose at the time of exposure. {@code rawToField} is
     * the heading correction in use, or null without odometry.
     */
    private PoseHistory.Sample readObservation(LimelightVision.Frame frame, Rotation2d rawToField) {
        if (frame == null) {
            return null;
        }

        double capture = frame.approximateCaptureNanos / 1e9;
        if (capture == lastFrameTime) return null; // Repeated camera result is not a new observation.
        if (capture < lastFrameTime) {
            reject("Vision frame out of order");
            return null;
        }
        PoseHistory.Sample past = history.sample(capture);
        if (past == null) {
            reject("Capture outside pose history");
            return null;
        }
        if (capture < turretReadyTime) {
            reject("Waiting for initial turret center");
            return null;
        }
        PoseHistory.Sample earlier = history.sample(capture - VisionLocalizationConstants.TURRET_SAMPLE_SECONDS);
        if (earlier == null) {
            reject("Waiting for turret angle history");
            return null;
        }
        double turretSpeed = Math.abs(past.turretDegrees - earlier.turretDegrees)
                / VisionLocalizationConstants.TURRET_SAMPLE_SECONDS;
        if (turretSpeed > VisionLocalizationConstants.maxTurretSpeedDegreesPerSecond
                || past.turretTrackingErrorDegrees > VisionLocalizationConstants.MAX_TURRET_TRACKING_ERROR_DEGREES) {
            reject("Turret motion too fast at exposure");
            return null;
        }

        Position position = frame.rawPose.getPosition().toUnit(DistanceUnit.METER);
        HiveFlatPoseSolver.Result result = HiveFlatPoseSolver.solve(position.x, position.y, position.z,
                frame.rawPose.getOrientation().getYaw(AngleUnit.RADIANS),
                frame.rawPose.getOrientation().getPitch(AngleUnit.RADIANS),
                frame.rawPose.getOrientation().getRoll(AngleUnit.RADIANS), past.turretDegrees);
        if (result == null) {
            tilt = Double.NaN;
            clearHiveMotion();
            reject("HIVE geometry / floor / level mismatch");
            return null;
        }

        // The solver's heading is the camera's (turret yaw minus the turret angle); turn it to the
        // chassis heading. Position and HIVE tilt do not depend on it.
        Pose2d chassisInMap = new Pose2d(result.chassisPose.getTranslation(), result.chassisPose.getRotation()
                .minus(Rotation2d.fromDegrees(VisionLocalizationConstants.TURRET_CENTER_CAMERA_YAW_DEGREES)));
        Pose2d fieldPoseAtCapture = toPinpointFrame(chassisInMap,
                rawToField != null ? past.odometry.getRotation().plus(rawToField) : null);
        if (!isWithinField(fieldPoseAtCapture)) {
            tilt = Double.NaN;
            clearHiveMotion();
            reject("Corrected vision pose outside field bounds");
            return null;
        }
        correctedVision = fieldPoseAtCapture;
        lastFrameStill = wasStill(capture, past);
        tilt = result.hiveTiltDegrees;
        updateHiveMotion(capture, frame.pipeline);
        if (frame.pipeline != lastPipeline
                || capture - lastFrameTime > VisionLocalizationConstants.MAX_FRAME_GAP_SECONDS) {
            resetAlignmentConfirmation();
        }
        lastPipeline = frame.pipeline;
        lastFrameTime = capture;
        lastQualifiedSample = past;
        return past;
    }

    /**
     * Whether a frame can be trusted for heading: the turret estimate had reached its command, and over
     * the preceding {@link VisionLocalizationConstants#FORCED_HEADING_STILL_SECONDS} neither the turret
     * estimate nor the chassis heading moved more than the limits.
     */
    private boolean wasStill(double capture, PoseHistory.Sample past) {
        PoseHistory.Sample before = history.sample(capture - VisionLocalizationConstants.FORCED_HEADING_STILL_SECONDS);
        return before != null
                && past.turretTrackingErrorDegrees <= VisionLocalizationConstants.FORCED_HEADING_MAX_TURRET_ERROR_DEGREES
                && Math.abs(past.turretDegrees - before.turretDegrees)
                        <= VisionLocalizationConstants.FORCED_HEADING_MAX_TURRET_CHANGE_DEGREES
                && Math.abs(past.odometry.getRotation().minus(before.odometry.getRotation()).getDegrees())
                        <= VisionLocalizationConstants.FORCED_HEADING_MAX_CHASSIS_TURN_DEGREES;
    }

    private FieldAlignment stationaryAlignment(PoseHistory.Sample past) {
        if (!lastFrameStill) {
            resetAlignmentConfirmation();
            status = "Waiting for still turret and chassis heading";
            return null;
        }
        Translation2d position = correctedVision.getTranslation();
        for (int i = 0; i < alignmentFrames; i++) {
            if (stableVisionPositions[i].getDistance(position)
                    > VisionLocalizationConstants.ALIGNMENT_POSITION_TOLERANCE_METERS) {
                resetAlignmentConfirmation();
                break;
            }
        }
        stableVisionPositions[alignmentFrames] = position;
        stableOdometry[alignmentFrames] = past.odometry;
        stableHeadingErrors[alignmentFrames] =
                correctedVision.getRotation().minus(past.odometry.getRotation()).getRadians();
        alignmentFrames++;
        status = "Confirming stationary vision: " + alignmentFrames + "/"
                + VisionLocalizationConstants.MIN_ALIGNMENT_FRAMES;
        if (alignmentFrames < VisionLocalizationConstants.MIN_ALIGNMENT_FRAMES) return null;

        double sin = 0, cos = 0;
        for (double error : stableHeadingErrors) {
            sin += Math.sin(error);
            cos += Math.cos(error);
        }
        Rotation2d rotation = new Rotation2d(Math.atan2(sin, cos));
        for (double error : stableHeadingErrors) {
            if (Math.abs(new Rotation2d(error).minus(rotation).getDegrees())
                    > VisionLocalizationConstants.FORCED_HEADING_MAX_SPREAD_DEGREES) {
                resetAlignmentConfirmation();
                status = "Stationary vision heading unstable; retrying";
                return null;
            }
        }
        Translation2d offset = new Translation2d();
        for (int i = 0; i < stableVisionPositions.length; i++) {
            offset = offset.plus(stableVisionPositions[i]
                    .minus(stableOdometry[i].getTranslation().rotateBy(rotation)));
        }
        offset = offset.times(1.0 / stableVisionPositions.length);
        headingCalibrated = true;
        stationaryAligned = true;
        return applyAlignment(past, new FieldAlignment(rotation, offset),
                "Pinpoint X/Y and heading aligned from 5 stable stationary frames");
    }

    private void resetAlignmentConfirmation() {
        alignmentFrames = 0;
    }

    private static Pose2d toPinpointFrame(Pose2d mapPose, Rotation2d pinpointHeading) {
        Rotation2d axes = Rotation2d.fromDegrees(VisionLocalizationConstants.MAP_TO_PINPOINT_YAW_DEGREES);
        double center = DistanceUnit.INCH.toMeters(VisionLocalizationConstants.FIELD_CENTER_INCHES);
        Rotation2d heading = mapPose.getRotation().plus(axes);
        Translation2d position = mapPose.getTranslation().rotateBy(axes)
                .plus(new Translation2d(center, center));
        Translation2d pivotOffset = new Translation2d(VisionLocalizationConstants.TURRET_PIVOT_FORWARD_METERS,
                VisionLocalizationConstants.TURRET_PIVOT_LEFT_METERS);
        return new Pose2d(position.minus(pivotOffset.rotateBy(pinpointHeading != null ? pinpointHeading : heading)), heading);
    }

    private static boolean isWithinField(Pose2d pose) {
        double margin = VisionLocalizationConstants.FIELD_BOUNDARY_MARGIN_METERS;
        double max = DistanceUnit.INCH.toMeters(2 * VisionLocalizationConstants.FIELD_CENTER_INCHES) + margin;
        return pose.getX() >= -margin && pose.getX() <= max
                && pose.getY() >= -margin && pose.getY() <= max;
    }

    private void clearHiveMotion() {
        motionWindowStart = Double.NaN;
        stableHiveSide = 0;
        hiveMotionState = HiveMotionState.UNKNOWN;
    }

    private void updateHiveMotion(double capture, int pipeline) {
        if (pipeline != lastPipeline || capture - lastFrameTime
                > VisionLocalizationConstants.MAX_FRAME_GAP_SECONDS) {
            clearHiveMotion();
        }
        if (Double.isNaN(motionWindowStart)) {
            startHiveMotionWindow(capture);
            return;
        }

        motionWindowMin = Math.min(motionWindowMin, tilt);
        motionWindowMax = Math.max(motionWindowMax, tilt);
        if (capture - motionWindowStart < HIVE_MOTION_WINDOW_SECONDS) {
            return;
        }

        double change = tilt - motionWindowTilt;
        if (motionWindowMax - motionWindowMin <= HIVE_STILL_CHANGE_DEGREES) {
            hiveMotionState = HiveMotionState.STILL;
            stableHiveSide = Math.abs(tilt) >= HIVE_MIN_SIDE_DEGREES ? Math.signum(tilt) : 0;
        } else if (change * stableHiveSide <= -HIVE_MOTION_CHANGE_DEGREES) {
            hiveMotionState = HiveMotionState.TILTING_TO_OTHER_SIDE;
        } else {
            hiveMotionState = HiveMotionState.UNKNOWN;
        }
        startHiveMotionWindow(capture);
    }

    private void startHiveMotionWindow(double capture) {
        motionWindowStart = capture;
        motionWindowTilt = tilt;
        motionWindowMin = tilt;
        motionWindowMax = tilt;
    }

    private void reject(String reason) {
        resetAlignmentConfirmation();
        status = reason;
        rejected++;
    }

    public Pose2d getCorrectedVision() { return correctedVision; }
    /** Odometry at the same exposure as the current qualified vision result, or null if invalid. */
    public Pose2d getComparisonOdometry(LimelightVision.Frame currentFrame) {
        if (currentFrame == null || lastQualifiedSample == null
                || currentFrame.approximateCaptureNanos / 1e9 != lastQualifiedSample.time
                || lastUpdateTime < lastQualifiedSample.time
                || (lastUpdateTime - lastQualifiedSample.time) * 1000 > VisionConstants.maxFrameAgeMs) {
            return null;
        }
        return lastQualifiedSample.odometry;
    }
    public Pose2d getFreshVisionPose() {
        return getVisionAgeSeconds() * 1000.0 <= VisionConstants.maxFrameAgeMs ? correctedVision : null;
    }
    public double getVisionAgeSeconds() { return lastUpdateTime - lastFrameTime; }
    /** Latest valid tilt, in degrees, or NaN when the observation is stale. */
    public double getHiveTiltDegrees() {
        return lastUpdateTime - lastFrameTime
                <= VisionLocalizationConstants.MAX_FRAME_GAP_SECONDS ? tilt : Double.NaN;
    }

    public HiveMotionState getHiveMotionState() {
        return Double.isFinite(getHiveTiltDegrees()) ? hiveMotionState : HiveMotionState.UNKNOWN;
    }
    public double getLastAlignmentAgeSeconds() { return lastUpdateTime - lastAlignmentTime; }
    public double getLastPositionErrorMeters() { return lastPositionErrorMeters; }
    public int getAlignmentFrames() { return alignmentFrames; }
    public String getStatus() { return status; }
    public String getForcedAlignmentStatus() { return forcedAlignmentStatus; }
    public String getShotAlignmentStatus() { return shotAlignmentStatus; }
    /** Whether a forced alignment has corrected the heading since this OpMode started. */
    public boolean isHeadingCalibrated() { return headingCalibrated; }
    public int getAcceptedCount() { return accepted; }
    public int getRejectedCount() { return rejected; }
}
