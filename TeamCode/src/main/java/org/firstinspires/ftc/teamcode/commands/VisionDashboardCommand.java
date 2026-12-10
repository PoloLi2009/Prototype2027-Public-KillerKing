package org.firstinspires.ftc.teamcode.commands;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.geometry.Pose2d;

import org.firstinspires.ftc.teamcode.subsystems.localization.VisionLocalization;
import org.firstinspires.ftc.teamcode.subsystems.localization.VisionLocalizationConstants;
import org.firstinspires.ftc.teamcode.subsystems.vision.LimelightVision;

import java.util.function.Consumer;

/** Read-only Dashboard curves; both poses are in field coordinates at the camera exposure time. */
public final class VisionDashboardCommand extends CommandBase {
    private final LimelightVision vision;
    private final VisionLocalization localization;
    private final Consumer<TelemetryPacket> sendPacket;
    private double nextPublish;

    public VisionDashboardCommand(LimelightVision vision, VisionLocalization localization) {
        this(vision, localization, packet -> FtcDashboard.getInstance().sendTelemetryPacket(packet));
    }

    public VisionDashboardCommand(LimelightVision vision, VisionLocalization localization,
                                  Consumer<TelemetryPacket> sendPacket) {
        this.vision = vision;
        this.localization = localization;
        this.sendPacket = sendPacket;
    }

    @Override
    public void initialize() {
        nextPublish = 0;
    }

    @Override
    public void execute() {
        double now = System.nanoTime() / 1e9;
        if (now < nextPublish) return;
        nextPublish = now + VisionLocalizationConstants.DASHBOARD_PERIOD_SECONDS;
        Pose2d odometry = localization.getComparisonOdometry(vision.getLatestQualifiedFrame());
        Pose2d camera = localization.getCorrectedVision();
        boolean valid = odometry != null && camera != null;
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("OD_minus_LL_X_cm", valid ? (odometry.getX() - camera.getX()) * 100 : 0.0);
        packet.put("OD_minus_LL_Y_cm", valid ? (odometry.getY() - camera.getY()) * 100 : 0.0);
        packet.put("OD_minus_LL_Heading_deg", valid
                ? odometry.getRotation().minus(camera.getRotation()).getDegrees() : 0.0);
        packet.put("LL_valid", valid ? 1 : 0);
        sendPacket.accept(packet);
    }
}
