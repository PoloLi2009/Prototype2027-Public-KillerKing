package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterLiveTuningConstants;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

@TeleOp(name = "Four Ball PIDF Tuner", group = "Quest")
public final class FourBallPidfTuner extends LinearOpMode {
    @Override public void runOpMode() throws InterruptedException {
        Shooter shooter = null;
        Intake intake = null;
        Gate gate = null;
        try {
            telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
            shooter = new Shooter(hardwareMap);
            shooter.stop();
            intake = new Intake(hardwareMap);
            intake.stop();
            gate = new Gate(hardwareMap);
            Turret turret = new Turret(hardwareMap);
            while (opModeInInit()) {
                telemetry.addLine("四球 PIDF | START 后云台回中，固定车身，确认朝向和场地净空");
                telemetry.addLine("每次装四球，主操 A 启动一轮，B 取消。只给建议，不写比赛参数");
                telemetry.addData("ShooterLiveTuningConstants", "%.0f RPM / 每组 %d 轮 / 送料 %.2f s",
                        ShooterLiveTuningConstants.TARGET_RPM, ShooterLiveTuningConstants.MIN_VOLLEYS_PER_CANDIDATE,
                        ShooterLiveTuningConstants.FEED_SECONDS);
                telemetry.update();
                sleep(100);
            }
            if (isStopRequested()) return;
            FourBallSession session;
            try {
                session = new FourBallSession();
            } catch (IllegalArgumentException ex) {
                while (opModeIsActive()) {
                    telemetry.addData("配置错误", ex.getMessage());
                    telemetry.update();
                    sleep(100);
                }
                return;
            }
            turret.setOffsetDegrees(0);
            FourBallTrial trial = new FourBallTrial(shooter, intake, gate, session);
            double next = 0;
            while (opModeIsActive()) {
                double now = getRuntime();
                trial.tick(now, gamepad1);
                if (now >= next) {
                    show(trial);
                    next = now + .15;
                }
                sleep(10);
            }
        } finally {
            if (intake != null) intake.stop();
            if (gate != null) gate.setOpen(false);
            if (shooter != null) shooter.stop();
            CommandScheduler.getInstance().reset();
        }
    }

    private void show(FourBallTrial trial) {
        FourBallSession s = trial.session;
        FourBallSession.Candidate c = s.current();
        if (c == null) {
            FourBallSession.Candidate best = s.winner();
            telemetry.addData("结束 | 未写入参数", "%.0f RPM", s.settings.target);
            if (best == null) telemetry.addLine("没有合格组，请检查转速与送料");
            else {
                telemetry.addData("推荐组", "%s | %.2f 分", best.name, best.score());
                telemetry.addData("P / I", "%.8f / %.8f", best.p, best.i);
                telemetry.addData("D / F", "%.9f / %.8f", best.d, best.f);
            }
            for (FourBallSession.Candidate g : s.groups) {
                if (g.excluded != null) telemetry.addData(g.name, g.excluded);
                else telemetry.addData(g.name, "%.2f 分，%d 轮", g.score(), g.count);
            }
        } else {
            telemetry.addLine("主操 LT 进球 | LB 反转 | A 测四球 | B 取消");
            telemetry.addData("轮次", "%d/%d | %s | %s", s.round(), s.settings.minimumVolleys, c.name, trial.phase);
            telemetry.addLine(c.gains());
            telemetry.addData("目标 RPM", "%.0f", s.settings.target);
            if (trial.phase != FourBallTrial.Phase.IDLE)
                telemetry.addData("实测 RPM / 功率", "%.0f / %.3f", trial.shooter.getFilteredRpm(), trial.shooter.getPower());
        }
        telemetry.addLine(trial.message);
        if (trial.result != null && trial.result.valid) {
            telemetry.addData("最低转速 / 过冲", "%.0f / %.0f RPM", trial.result.lowest, trial.result.overshoot);
            if (trial.result.recoveryTime > s.settings.recoverySeconds)
                telemetry.addLine("送料结束后未在采样期内稳定回速");
            else telemetry.addData("送料结束后回速", "%.0f ms", trial.result.recoveryTime * 1000);
        }
        telemetry.update();
    }
}
