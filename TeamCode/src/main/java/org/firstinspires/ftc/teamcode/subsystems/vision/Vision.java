package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import java.util.List;

/** Overturn's MT1 validation and HIVE solve, separated from its chassis/shooter controls. */
public final class Vision extends SubsystemBase {
    public static final class Observation {
        public final Pose2D mapPose;
        public final long captureNanos;
        public final double timestamp;
        public final double hiveAngleDegrees;
        Observation(Pose2D pose, long capture, double stamp, double tilt) {
            mapPose = pose; captureNanos = capture; timestamp = stamp; hiveAngleDegrees = tilt;
        }
    }
    private final Limelight3A camera;
    private final Alliance alliance;
    private final int pipeline;
    private final long startedAtMs;
    private double physicalTimestamp = Double.NaN;
    private long physicalSeenNanos, captureNanos, lastPipelineAttempt;
    private boolean stopped, initFinished;
    private Observation observation;
    private CellCluster lastRaisedCell;
    private Pose3D rawPose;
    private String status = "Waiting for AprilTags";
    private int tags;

    public Vision(HardwareMap hardwareMap, Alliance alliance) {
        this.alliance = alliance;
        pipeline = alliance == Alliance.BLUE ? VisionConstants.bluePipelineIndex : VisionConstants.redPipelineIndex;
        camera = hardwareMap.tryGet(Limelight3A.class, VisionConstants.limelightName);
        startedAtMs = System.currentTimeMillis();
        if (camera == null) { status = "Limelight not configured"; return; }
        camera.setPollRateHz(VisionConstants.pollRateHz);
        camera.start();
    }

    /** Select only during INIT; no alliance or map switching during the match. */
    public void preparePipeline() {
        if (camera == null || stopped || initFinished) return;
        LLResult result = camera.getLatestResult();
        if (result == null || result.getPipelineIndex() != pipeline) {
            long now = System.nanoTime();
            if (now - lastPipelineAttempt >= 1_000_000_000L) {
                lastPipelineAttempt = now;
                camera.pipelineSwitch(pipeline);
            }
        }
        periodic();
    }
    public void finishPipelineSetup() { initFinished = true; }

    @Override public void periodic() {
        observation = null; rawPose = null; tags = 0;
        if (stopped) return;
        if (camera == null) { status = "Limelight not configured"; return; }
        if (!camera.isConnected()) { status = "Limelight disconnected"; return; }
        LLResult result = camera.getLatestResult();
        if (result == null) { status = "No Limelight result"; return; }
        if (!result.isValid()) { status = "Limelight result invalid"; return; }
        if (result.getPipelineIndex() != pipeline) {
            status = "Waiting for pipeline " + pipeline + "; current " + result.getPipelineIndex(); return;
        }
        long age = result.getStaleness();
        if (age < 0 || age > VisionConstants.maxResultAgeMs) { status = "Limelight result stale"; return; }
        if (result.getControlHubTimeStamp() < startedAtMs) { status = "Waiting for this OpMode's frame"; return; }
        double timestamp = result.getTimestamp();
        if (!Double.isFinite(timestamp) || timestamp <= 0) { status = "Invalid frame timestamp"; return; }
        long now = System.nanoTime();
        double captureLatency = result.getCaptureLatency(), targetingLatency = result.getTargetingLatency();
        double captureAgeMs = age + captureLatency + targetingLatency;
        if (!Double.isFinite(captureAgeMs) || captureLatency < 0 || targetingLatency < 0
                || captureAgeMs > VisionConstants.maxResultAgeMs) { status = "MT1 capture stale or invalid"; return; }
        if (timestamp != physicalTimestamp) {
            if (Double.isFinite(physicalTimestamp) && timestamp < physicalTimestamp) {
                status = "Out-of-order camera timestamp"; return;
            }
            physicalTimestamp = timestamp;
            physicalSeenNanos = now;
            captureNanos = now - (long) (captureAgeMs * 1e6);
        }
        if (now - physicalSeenNanos > VisionConstants.maxResultAgeMs * 1_000_000L
                || now - captureNanos > VisionConstants.maxResultAgeMs * 1_000_000L) {
            status = "Limelight physical frame frozen or expired"; return;
        }
        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) { status = "No AprilTag detections"; return; }
        int usable = 0;
        for (LLResultTypes.FiducialResult tag : fiducials) {
            CellCluster cluster = CellCluster.forTagId(tag.getFiducialId()).orElse(null);
            if (cluster == null || !cluster.isForAlliance(alliance)) continue;
            double area = tag.getTargetArea() * 100;
            if (Double.isFinite(area) && area >= VisionConstants.minimumTargetArea) usable++;
        }
        tags = result.getBotposeTagCount();
        if (tags < VisionConstants.minimumBotposeTagCount || usable < VisionConstants.minimumBotposeTagCount) {
            status = "Need at least " + VisionConstants.minimumBotposeTagCount + " usable selected-alliance HIVE tags"; return;
        }
        rawPose = result.getBotpose();
        VisionMath.HiveSolveResult solve = VisionMath.solveHiveFlatPose(rawPose,
                VisionConstants.hivePivotHeightInches, VisionConstants.maximumHiveTiltDegrees,
                VisionConstants.robotLevelToleranceDegrees);
        status = solve.status;
        if (solve.correction == null) return;
        double tilt = solve.correction.hiveAngleDegrees;
        observation = new Observation(solve.correction.robotPose, captureNanos, timestamp, tilt);
        if (Math.abs(tilt) >= VisionConstants.minimumHiveAimTiltDegrees) {
            // The audience CELL is at +map X. Negative rotation about map Y raises it.
            lastRaisedCell = CellCluster.forSide(alliance, tilt < 0.0);
        }
    }
    public Observation getObservation() { return observation; }
    public CellCluster getLastRaisedCell() { return lastRaisedCell; }
    public Pose3D getRawPose() { return rawPose; }
    public String getStatus() { return status; }
    public Alliance getAlliance() { return alliance; }
    public int getExpectedPipeline() { return pipeline; }
    public int getTagCount() { return tags; }
    public void stop() {
        stopped = true; observation = null; rawPose = null; lastRaisedCell = null;
        if (camera != null) camera.stop();
    }
}
