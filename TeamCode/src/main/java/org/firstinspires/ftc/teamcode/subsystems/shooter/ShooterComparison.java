package org.firstinspires.ftc.teamcode.subsystems.shooter;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Tuning 里分别保留各控制器最近一次连续送料的结果，不依赖掉速识别或球数。 */
public final class ShooterComparison {
    private final Round fourBall = new Round();
    private final Round pidf = new Round();
    private final Round sysId = new Round();
    private Round current;

    public void update(boolean feeding, Shooter shooter) {
        if (!feeding || !shooter.isFlywheelEnabled() || shooter.isManualPower()
                || !(shooter.getTargetRpm() > 0)) {
            current = null;
            return;
        }
        Round round = shooter.isFourBallEnabled() ? fourBall : shooter.isSysIdEnabled() ? sysId : pidf;
        if (current != round) {
            current = round;
            current.reset(shooter.getTargetRpm());
        }
        current.sample(shooter.getTargetRpm(), shooter.getFilteredRpm());
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("送料 RPM  起始目标 / 平均绝对误差 / 最大欠速 / 最大超速");
        fourBall.show(telemetry, "四球补偿");
        pidf.show(telemetry, "PIDF");
        sysId.show(telemetry, "SysId 2");
    }

    private static final class Round {
        private int samples;
        private double startTarget, totalError, maxBelow, maxAbove;

        void reset(double target) {
            startTarget = target;
            samples = 0;
            totalError = maxBelow = maxAbove = 0;
        }

        void sample(double target, double rpm) {
            double error = target - rpm;
            samples++;
            totalError += Math.abs(error);
            maxBelow = Math.max(maxBelow, error);
            maxAbove = Math.max(maxAbove, -error);
        }

        void show(Telemetry telemetry, String name) {
            if (samples == 0) {
                telemetry.addData(name, "等待送料");
            } else {
                telemetry.addData(name, "%.0f / %.1f / %.0f / %.0f",
                        startTarget, totalError / samples, maxBelow, maxAbove);
            }
        }
    }
}
