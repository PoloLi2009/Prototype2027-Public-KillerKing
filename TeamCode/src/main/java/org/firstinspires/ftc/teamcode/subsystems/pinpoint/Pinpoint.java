package org.firstinspires.ftc.teamcode.subsystems.pinpoint;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

public final class                Pinpoint extends SubsystemBase {
    private final GoBildaPinpointDriver driver;
    private final Pose2D startPose;
    private boolean startPoseSet;
    private Pose2D pose;
    private Pose2d rawOdometry;
    private int rewrites;
    private double speedMetersPerSecond = Double.NaN;
    private double turnDegreesPerSecond = Double.NaN;
    private String status = "未配置";

    /** Starts at {@link PinpointConstants#START_POSE} (field center). */
    public Pinpoint(HardwareMap hardwareMap) {
        this(hardwareMap, PinpointConstants.START_POSE);
    }

    /** Resets the Pinpoint and writes {@code startPose} once it first reports READY. */
    public Pinpoint(HardwareMap hardwareMap, Pose2D startPose) {
        this.startPose = startPose;
        GoBildaPinpointDriver configuredDriver = null;
        try {
            GoBildaPinpointDriver device = hardwareMap.tryGet(
                    GoBildaPinpointDriver.class, PinpointConstants.DEVICE_NAME);
            if (device != null) {
                device.setOffsets(PinpointConstants.X_OFFSET_MM,
                        PinpointConstants.Y_OFFSET_MM, DistanceUnit.MM);
                device.setEncoderDirections(PinpointConstants.X_ENCODER_DIRECTION,
                        PinpointConstants.Y_ENCODER_DIRECTION);
                device.resetPosAndIMU();
                configuredDriver = device;
                status = "等待 READY";
            }
        } catch (RuntimeException error) {
            status = "初始化失败";
            RobotLog.ee("KillerKingPinpoint", error, "Could not configure Pinpoint '%s'",
                    PinpointConstants.DEVICE_NAME);
        }
        driver = configuredDriver;
    }

    @Override
    public void periodic() {
        speedMetersPerSecond = Double.NaN;
        turnDegreesPerSecond = Double.NaN;
        if (driver == null) {
            return;
        }

        driver.update();
        GoBildaPinpointDriver.DeviceStatus deviceStatus = driver.getDeviceStatus();
        status = deviceStatus.toString();
        if (deviceStatus != GoBildaPinpointDriver.DeviceStatus.READY) {
            pose = null;
            rawOdometry = null;
            return;
        }

        if (!startPoseSet) {
            driver.setPosition(startPose);
            startPoseSet = true;
            // The bulk read above still contains the pose from before this write.
            updatePose(startPose);
            return;
        }

        Pose2D measuredPose = driver.getPosition();
        if (Double.isFinite(measuredPose.getX(DistanceUnit.INCH))
                && Double.isFinite(measuredPose.getY(DistanceUnit.INCH))
                && Double.isFinite(measuredPose.getHeading(AngleUnit.DEGREES))) {
            updatePose(measuredPose);
            speedMetersPerSecond = Math.hypot(driver.getVelX(DistanceUnit.METER),
                    driver.getVelY(DistanceUnit.METER));
            turnDegreesPerSecond = driver.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        } else {
            pose = null;
            rawOdometry = null;
            status = "位姿数据无效";
        }
    }

    private void updatePose(Pose2D measuredPose) {
        rawOdometry = new Pose2d(measuredPose.getX(DistanceUnit.METER),
                measuredPose.getY(DistanceUnit.METER),
                new Rotation2d(measuredPose.getHeading(AngleUnit.RADIANS)));
        pose = measuredPose;
    }

    /** Apply a full, already transported chassis pose from the imported vision pipeline. */
    public boolean applyVisionPose(Pose2D corrected) {
        if (driver == null || rawOdometry == null || corrected == null
                || !Double.isFinite(corrected.getX(DistanceUnit.METER))
                || !Double.isFinite(corrected.getY(DistanceUnit.METER))
                || !Double.isFinite(corrected.getHeading(AngleUnit.RADIANS))) return false;
        driver.setPosition(corrected);
        rewrites++;
        updatePose(corrected);
        return true;
    }

    /** How many times vision has rewritten the Pinpoint pose since this OpMode started. */
    public int getRewriteCount() {
        return rewrites;
    }

    public String getStatus() { return status; }

    public double getSpeedMetersPerSecond() {
        return speedMetersPerSecond;
    }

    public double getTurnDegreesPerSecond() {
        return turnDegreesPerSecond;
    }

    public Pose2d getRawOdometry() {
        return rawOdometry;
    }

    /** Returns the usable pose in the latest field alignment, or null when odometry is unavailable. */
    public Pose2D getPose() {
        return pose;
    }

    public void addTelemetry(Telemetry telemetry) {
        addTelemetry(telemetry, "X/Y/Heading");
    }

    public void addTelemetry(Telemetry telemetry, String poseLabel) {
        telemetry.addData("Pinpoint (od)", status);
        if (pose != null) {
            telemetry.addData(poseLabel, "%.2f / %.2f in / %.1f°",
                    pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH),
                    pose.getHeading(AngleUnit.DEGREES));
        } else {
            telemetry.addData(poseLabel, "Waiting for pose");
        }
    }
}
