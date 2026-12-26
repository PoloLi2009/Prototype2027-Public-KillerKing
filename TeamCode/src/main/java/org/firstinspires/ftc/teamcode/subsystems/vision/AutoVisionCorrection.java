package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.AutoEndPose;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import java.util.function.Consumer;

import static org.firstinspires.ftc.teamcode.subsystems.vision.VisionPoseHistory.*;

/** Reuse Pedro's Pinpoint localizer. Do not construct a second driver or reset the IMU. */
public final class AutoVisionCorrection {
    private static final double MAX_SHIFT_CM = 20, MAX_TURN_DEG = 12;
    private static final double MAX_SPEED_IN_S = 20, MAX_TURN_DEG_S = 45;
    private final VisionPoseHistory history = new VisionPoseHistory();
    private final VisionCalibration calibration = new VisionCalibration(true);
    private int writes;
    private long blockedThrough = Long.MIN_VALUE;
    private long settleUntil;
    private String status = "等待视觉";

    public int count() { return writes; }
    public boolean settling() { return System.nanoTime() < settleUntil; }

    public void update(Follower follower, GoBildaPinpointDriver pinpoint, Vision vision,
                       Turret turret, boolean init, boolean firing) {
        if (init) follower.localizer.update(); // Read sensors only. Never drive during INIT.
        long now = System.nanoTime();
        double angle = turret.getMeasuredOffsetDegrees(now / 1e9);
        boolean measured = turret.hasAnalogFeedback() && Double.isFinite(turret.getLastAnalogVoltage());
        if (init && !measured) {
            status = "无云台反馈，START 后校准";
            return;
        }
        double error = measured ? 0 : Math.abs(turret.getOffsetDegrees() - angle);
        boolean ready = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        correct(now, ready ? follower.pose() : null, follower.velocity(), angle, error,
                vision.getObservation(), vision.getAlliance(), vision.getLastRaisedCell(), firing,
                follower::setPose);
    }

    void correct(long now, Pose pose, Velocity velocity, double angle, double trackingError,
                 Vision.Observation frame, Alliance alliance, CellCluster cell, boolean firing,
                 Consumer<Pose> setPose) {
        if (pose == null || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading()) || !Double.isFinite(angle) || !Double.isFinite(trackingError)) {
            blockedThrough = now;
            reject("等待有效 OD 和云台");
            return;
        }
        Pose2D od = AutoEndPose.fromPedro(pose);
        history.record(now, od, angle, trackingError);
        if (firing) {
            blockedThrough = now;
            reject("发射中暂停");
            return;
        }
        if (velocity == null || !(velocity.linSpeed() <= MAX_SPEED_IN_S)
                || !(Math.abs(Math.toDegrees(velocity.omega)) <= MAX_TURN_DEG_S)) {
            blockedThrough = now;
            reject("快速移动中暂停");
            return;
        }
        if (frame == null || frame.captureNanos <= blockedThrough || frame.captureNanos > now
                || now - frame.captureNanos > VisionConstants.maxResultAgeMs * 1_000_000L) {
            reject("等待新视觉帧");
            return;
        }
        Pose2D atCapture = history.chassisAtCapture(frame);
        if (atCapture == null) {
            reject("等待曝光时云台稳定");
            return;
        }
        Pose2D visual = history.transportToNow(frame.captureNanos, atCapture, od);
        if (visual == null) {
            reject("等待曝光时 OD 历史");
            return;
        }
        double shift = Math.hypot(x(visual) - x(od), y(visual) - y(od)) * 2.54;
        double turn = Math.abs(wrap(heading(visual) - heading(od)));
        if (!(shift <= MAX_SHIFT_CM && turn <= MAX_TURN_DEG)) {
            reject("偏差过大，保留 OD");
            return;
        }
        double seconds = now / 1e9;
        Pose2D corrected = calibration.update(seconds, od, visual, frame,
                velocity.linSpeed() * 2.54, Math.toDegrees(velocity.omega), false, false, alliance, cell);
        status = calibration.getStatus();
        if (corrected == null) return;

        // Pedro setPose updates both Pinpoint and the cached pose used by aiming this loop.
        setPose.accept(AutoEndPose.toPedro(corrected));
        history.rebase(od, corrected);
        calibration.markApplied(seconds, frame.timestamp);
        blockedThrough = now;
        settleUntil = now + 150_000_000L;
        writes++;
    }

    private void reject(String reason) {
        calibration.clearConfirmation();
        status = reason;
    }

    public void show(Telemetry telemetry) {
        telemetry.addData("自动视觉纠偏", "%d 次 | %s", writes, status);
    }
}
