package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.logging.LogRow;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystems.vision.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.vision.CellCluster;

import java.util.function.Supplier;

public final class TurretAimCommand extends CommandBase {
    private final Supplier<Pose2D> poseSource;
    private final Alliance alliance;
    private final Supplier<CellCluster> raisedCellSource;
    private final Turret turret;
    private boolean enabled = true;
    private CellCluster targetCell;
    private double targetDistanceCm = Double.NaN;
    private double targetDeltaXInches = Double.NaN;
    private double robotYInches = Double.NaN;
    private double relativeTargetDegrees;
    private boolean targetReachable = true;
    private boolean hasPose;

    public TurretAimCommand(Supplier<Pose2D> poseSource, Alliance alliance,
                            Supplier<CellCluster> raisedCellSource, Turret turret) {
        this.poseSource = poseSource;
        this.alliance = alliance;
        this.raisedCellSource = raisedCellSource;
        this.turret = turret;
        addRequirements(turret);
    }

    public void toggleAim() {
        enabled = !enabled;
    }

    /** Sets aim on or off regardless of the default; disabled aim re-centers the turret. */
    public void setAimEnabled(boolean enabled) {
        this.enabled = enabled;
    }

    @Override
    public void execute() {
        if (!enabled && turret.getOffsetDegrees() != 0.0) {
            turret.setOffsetDegrees(0);
        }

        Pose2D pose = poseSource.get();
        hasPose = pose != null;
        if (pose == null) {
            targetDistanceCm = Double.NaN;
            targetDeltaXInches = Double.NaN;
            robotYInches = Double.NaN;
            return;
        }

        double x = pose.getX(DistanceUnit.INCH);
        double y = pose.getY(DistanceUnit.INCH);
        robotYInches = y;
        CellCluster raisedCell = raisedCellSource.get();
        if (raisedCell != null) {
            targetCell = raisedCell;
        } else if (targetCell == null) {
            targetCell = CellCluster.forSide(alliance, y < TurretConstants.SWITCH_Y_INCHES);
        }
        double deltaX = targetCell.getTargetXInches() - x;
        double deltaY = targetCell.getTargetYInches() - y;
        targetDeltaXInches = Math.abs(deltaX);
        targetDistanceCm = DistanceUnit.CM.fromInches(Math.hypot(deltaX, deltaY));

        if (!enabled) {
            targetReachable = true;
            return;
        }

        double fieldTargetDegrees = Math.toDegrees(Math.atan2(deltaY, deltaX));
        relativeTargetDegrees = wrapDegrees(fieldTargetDegrees - pose.getHeading(AngleUnit.DEGREES));
        double offsetDegrees = wrapDegrees(relativeTargetDegrees - TurretConstants.CENTER_FACING_DEGREES);
        targetReachable = Math.abs(offsetDegrees) <= TurretConstants.MAX_OFFSET_DEGREES;
        turret.setOffsetDegrees(offsetDegrees);
    }

    public CellCluster getTargetCell() {
        return targetCell;
    }

    public double getTargetDistanceCm() {
        return targetDistanceCm;
    }

    public double getTargetDeltaXInches() {
        return targetDeltaXInches;
    }

    public double getRobotYInches() {
        return robotYInches;
    }

    /**
     * True while aiming is on, there is a pose, and the target lies in the turret's dead zone: outside
     * the +/- MAX_OFFSET_DEGREES travel, so the turret stops at its limit instead of on the target.
     */
    public boolean isInDeadZone() {
        return enabled && hasPose && !targetReachable;
    }

    public boolean isTurretOnTarget() {
        return enabled && hasPose && targetReachable
                && turret.isAtTarget(System.nanoTime() / 1e9, TurretConstants.ON_TARGET_TOLERANCE_DEGREES);
    }

    public void addLogData(LogRow row) {
        row.put("aim_enabled", enabled);
        row.put("aim_dead_zone", isInDeadZone());
        row.put("hive_cell", targetCell == null ? "" : targetCell.name());
        row.put("hive_x_in", targetCell == null ? Double.NaN : targetCell.getTargetXInches());
        row.put("hive_y_in", targetCell == null ? Double.NaN : targetCell.getTargetYInches());
        row.put("hive_distance_cm", targetDistanceCm);
        row.put("aim_relative_deg", enabled && hasPose ? relativeTargetDegrees : Double.NaN);
        row.put("turret_cmd_deg", turret.getOffsetDegrees());
        row.put("turret_servo_cmd", turret.getPosition());
    }

    public void addTelemetry(Telemetry telemetry) {
        boolean hasPose = poseSource.get() != null;
        telemetry.addData("自瞄", enabled ? (hasPose ? "ON" : "等待位姿") : "OFF");
        telemetry.addData("云台舵机位置", "%.3f", turret.getPosition());
        if (enabled && hasPose && targetCell != null) {
            double offset = turret.getOffsetDegrees();
            telemetry.addData("自瞄目标 (in)", "%s (%.2f, %.2f)",
                    targetCell.isAudienceSide() ? "观众侧" : "计分侧",
                    targetCell.getTargetXInches(), targetCell.getTargetYInches());
            telemetry.addData("目标相对车头", "%.1f°", relativeTargetDegrees);
            telemetry.addData("云台相对中位偏移", "%.1f° (限位 ±%.0f°)",
                    offset, TurretConstants.MAX_OFFSET_DEGREES);
            telemetry.addData("发射口指令朝向", "%.1f°",
                    wrapDegrees(TurretConstants.CENTER_FACING_DEGREES + offset));
            telemetry.addData("目标可达", targetReachable ? "是" : "超出行程");
        }
    }

    private static double wrapDegrees(double angle) {
        double wrapped = angle % 360;
        if (wrapped > 180) {
            return wrapped - 360;
        }
        if (wrapped < -180) {
            return wrapped + 360;
        }
        return wrapped;
    }
}
