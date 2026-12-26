package org.firstinspires.ftc.teamcode.commands;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.arcrobotics.ftclib.command.CommandBase;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.logging.LogRow;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.Pinpoint;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystems.vision.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionConstants;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionCalibration;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionPoseHistory;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import static org.firstinspires.ftc.teamcode.subsystems.vision.VisionPoseHistory.*;

/** Runs imported vision before turret aiming; feeding has no dependency on its outcome. */
public final class VisionUpdateCommand extends CommandBase {
    private final Vision vision;
    private final Pinpoint pinpoint;
    private final Turret turret;
    private final Runnable applied;
    private final BooleanSupplier firing;
    private final BooleanSupplier feedingShot;
    private final Consumer<TelemetryPacket> sendPacket;
    private final VisionPoseHistory history = new VisionPoseHistory();
    private final VisionCalibration calibration = new VisionCalibration();
    private Pose2D cameraChassisPose;
    private double turretOffset, nextDashboard;
    private Vision.Observation observation;

    public VisionUpdateCommand(Vision vision, Pinpoint pinpoint, Turret turret,
                               Runnable applied, BooleanSupplier firing, BooleanSupplier feedingShot) {
        this(vision, pinpoint, turret, applied, firing, feedingShot,
                packet -> FtcDashboard.getInstance().sendTelemetryPacket(packet));
    }
    public VisionUpdateCommand(Vision vision, Pinpoint pinpoint, Turret turret,
                               Runnable applied, BooleanSupplier firing, BooleanSupplier feedingShot,
                               Consumer<TelemetryPacket> sendPacket) {
        this.vision = vision; this.pinpoint = pinpoint; this.turret = turret;
        this.applied = applied; this.firing = firing; this.feedingShot = feedingShot; this.sendPacket = sendPacket;
        addRequirements(vision, pinpoint);
    }
    @Override public void execute() {
        long nowNanos = System.nanoTime();
        double now = nowNanos / 1e9;
        turretOffset = turret.getMeasuredOffsetDegrees(now);
        double turretError = turret.hasAnalogFeedback() && Double.isFinite(turret.getLastAnalogVoltage())
                ? 0.0 : Math.abs(turret.getOffsetDegrees() - turretOffset);
        Pose2D before = pinpoint.getPose();
        history.record(nowNanos, before, turretOffset, turretError);
        observation = vision.getObservation();
        if (observation != null && nowNanos - observation.captureNanos > VisionConstants.maxResultAgeMs * 1_000_000L) observation = null;
        cameraChassisPose = observation == null ? null : history.chassisAtCapture(observation);
        Pose2D visualNow = cameraChassisPose == null ? null
                : history.transportToNow(observation.captureNanos, cameraChassisPose, before);
        boolean rt = firing.getAsBoolean();
        Pose2D correction = calibration.update(now, before, visualNow, observation,
                pinpoint.getSpeedMetersPerSecond() * 100, pinpoint.getTurnDegreesPerSecond(), rt,
                rt && feedingShot.getAsBoolean(), vision.getAlliance(), vision.getLastRaisedCell());
        if (correction != null && pinpoint.applyVisionPose(correction)) {
            history.rebase(before, pinpoint.getPose());
            calibration.markApplied(now, observation.timestamp);
            applied.run();
        }
        if (now >= nextDashboard) {
            nextDashboard = now + VisionConstants.dashboardPeriodSeconds;
            Pose2D od = observation == null ? null : history.odometryAt(observation.captureNanos);
            boolean valid = cameraChassisPose != null && od != null && before != null;
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("OD_minus_LL_X_cm", valid ? (x(od) - x(cameraChassisPose)) * 2.54 : 0);
            packet.put("OD_minus_LL_Y_cm", valid ? (y(od) - y(cameraChassisPose)) * 2.54 : 0);
            packet.put("OD_minus_LL_Heading_deg", valid ? wrap(heading(od) - heading(cameraChassisPose)) : 0);
            packet.put("LL_valid", valid ? 1 : 0);
            sendPacket.accept(packet);
        }
    }
    public Pose2D getAimPose() { return pinpoint.getPose(); }
    public void forceVisionAlignment() { calibration.force(System.nanoTime() / 1e9); }

    public void addLogData(LogRow row) {
        Pose2D od = pinpoint.getPose();
        row.put("od_status", pinpoint.getStatus());
        row.put("od_x_in", od == null ? Double.NaN : x(od));
        row.put("od_y_in", od == null ? Double.NaN : y(od));
        row.put("od_heading_deg", od == null ? Double.NaN : heading(od));
        row.put("od_speed_mps", pinpoint.getSpeedMetersPerSecond());
        row.put("od_turn_deg_s", pinpoint.getTurnDegreesPerSecond());
        row.put("od_rewrites", pinpoint.getRewriteCount());
        row.put("vision_pipeline", vision.getExpectedPipeline());
        row.put("vision_status", vision.getStatus());
        row.put("vision_tags", vision.getTagCount());
        row.put("vision_age_ms", observation == null ? Double.NaN :
                (System.nanoTime() - observation.captureNanos) / 1e6);
        row.put("hive_tilt_deg", observation == null ? Double.NaN : observation.hiveAngleDegrees);
        row.put("vision_pose_valid", cameraChassisPose != null);
        row.put("vision_x_in", cameraChassisPose == null ? Double.NaN : x(cameraChassisPose));
        row.put("vision_y_in", cameraChassisPose == null ? Double.NaN : y(cameraChassisPose));
        row.put("vision_heading_deg", cameraChassisPose == null ? Double.NaN : heading(cameraChassisPose));
        row.put("calibration", calibration.getStatus());
        row.put("position_error_cm", calibration.getPositionErrorCm());
        row.put("heading_error_deg", calibration.getHeadingErrorDegrees());
        row.put("aim_error_deg", calibration.getAimErrorDegrees());
        row.put("turret_feedback_deg", turretOffset);
        row.put("turret_analog_v", turret.getLastAnalogVoltage());
    }

    public void addTelemetry(Telemetry telemetry) {
        pinpoint.addTelemetry(telemetry);
        telemetry.addData("Vision source", "pengjinDaniel Overturn");
        telemetry.addData("Limelight", "%s P%d / %s", vision.getAlliance() == Alliance.BLUE ? "Blue" : "Red",
                vision.getExpectedPipeline(), vision.getStatus());
        telemetry.addData("视觉校准", calibration.getStatus());
        telemetry.addData("自动校准差值 cm / 航向 / 瞄准", "%.1f cm / %+.1f° / %.1f°",
                calibration.getPositionErrorCm(), calibration.getHeadingErrorDegrees(), calibration.getAimErrorDegrees());
        telemetry.addData("自动校准冷却", "%.1f s / %d consistent frames / disabled while shooting",
                VisionConstants.calibrationIntervalSeconds, VisionConstants.calibrationFrames);
        telemetry.addData("Pinpoint 视觉改写次数", pinpoint.getRewriteCount());
        if (turret.hasAnalogFeedback() && Double.isFinite(turret.getLastAnalogVoltage())) {
            telemetry.addData("曝光时云台补偿", "Analog 实测 %+.1f° (%.3f V)；中位朝车右",
                    turretOffset, turret.getLastAnalogVoltage());
        } else {
            telemetry.addData("曝光时云台补偿", "Analog 未配置(%s)，估算 %+.1f°；中位朝车右",
                    TurretConstants.ANALOG_INPUT_NAME, turretOffset);
        }
        if (cameraChassisPose != null) {
            telemetry.addData("Limelight 车身 X/Y/Heading", "%.1f / %.1f in / %.1f°",
                    x(cameraChassisPose), y(cameraChassisPose), heading(cameraChassisPose));
            telemetry.addData("HIVE tilt / tags", "%.1f° / %d", observation.hiveAngleDegrees, vision.getTagCount());
        } else telemetry.addData("Limelight 车身位姿", "等待有效帧和曝光时云台历史");
    }
}
