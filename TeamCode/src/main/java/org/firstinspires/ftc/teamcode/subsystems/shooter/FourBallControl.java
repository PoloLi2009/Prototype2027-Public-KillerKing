package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants.FourBall;

/** 飞轮 PIDF 常态运行。每次连续送料只额外补偿一次，开挡时还不开始计时。 */
final class FourBallControl {
    private double lastTime = Double.NaN;
    private double lastRpm;
    private double lastTarget;
    private double activeP = FourBall.P;
    private double proportionalPower;
    private double feedforwardPower;
    private double integralPower;
    private double filteredRate;
    private double derivativePower;
    private double addedPower;
    private boolean wasFeeding;
    private double feedStart = Double.NaN;
    private double extraPower;
    private double startError = Double.NaN;
    private double peakAdded;
    private boolean triggered;

    void reset() {
        resetFeedback();
        wasFeeding = false;
        feedStart = Double.NaN;
        extraPower = 0;
        startError = Double.NaN;
        peakAdded = 0;
        triggered = false;
    }

    void resetFeedback() {
        lastTime = Double.NaN;
        activeP = FourBall.P;
        proportionalPower = 0;
        feedforwardPower = 0;
        integralPower = 0;
        filteredRate = 0;
        derivativePower = 0;
        addedPower = 0;
    }

    private double feedAssist(double elapsed, double error) {
        // 未送料或起始转速不合格时，elapsed 为 NaN。
        if (!Double.isFinite(elapsed) || elapsed <= FourBall.START_SECONDS
                || elapsed >= FourBall.END_SECONDS) return 0;

        // 30～55 ms 逐步给功率，避免慢一帧才开始补偿。
        if (elapsed < FourBall.FULL_SECONDS) {
            double progress = (elapsed - FourBall.START_SECONDS)
                    / (FourBall.FULL_SECONDS - FourBall.START_SECONDS);
            return FourBall.EXTRA_POWER * progress;
        }
        if (elapsed <= FourBall.TAPER_SECONDS) return FourBall.EXTRA_POWER;

        // 收尾时已回速就少补一点。仍低于目标 20 RPM 以上时保持全额补偿。
        double progress = (elapsed - FourBall.TAPER_SECONDS)
                / (FourBall.END_SECONDS - FourBall.TAPER_SECONDS);
        double recovered = Range.clip(1 - error / FourBall.TAPER_BAND_RPM, 0, 1);
        return FourBall.EXTRA_POWER * (1 - FourBall.TAPER_FRACTION * progress * recovered);
    }

    double power(double now, boolean feeding, double target, double rpm) {
        if (!Double.isFinite(now) || !Double.isFinite(target) || !Double.isFinite(rpm) || target <= 0) {
            reset();
            return 0;
        }
        double error = target - rpm;
        if (!feeding) {
            // 松开 RT 后只退出补偿，保留这一轮的数据，直到下一次送料。
            wasFeeding = false;
            feedStart = Double.NaN;
        } else if (!wasFeeding) {
            // 保留空转时已学到的稳态修正，不能在首球到来前清空 PIDF。
            peakAdded = 0;
            triggered = false;
            wasFeeding = true;
            startError = error;
            // 台架是在到速后开始送料。启动中不追加功率，也不延后补发。
            if (Math.abs(error) <= ShooterConstants.FEED_START_RPM) feedStart = now;
        }
        double elapsed = now - feedStart;
        activeP = elapsed >= 0 && elapsed < FourBall.FEED_P_SECONDS ? FourBall.FEED_P : FourBall.P;
        extraPower = feedAssist(elapsed, error);
        double dt = now - lastTime;
        boolean validDt = dt > 0 && dt <= FourBall.MAX_SAMPLE_SECONDS;
        if (Math.abs(target - lastTarget) > FourBall.INTEGRAL_BAND_RPM) integralPower = 0;

        // D 对实测转速求导。目标转速变化不会产生微分冲击，测速阶梯再经过一阶低通。
        filteredRate = validDt ? (FourBall.D_FILTER_SECONDS * filteredRate + lastRpm - rpm)
                / (FourBall.D_FILTER_SECONDS + dt) : 0;
        derivativePower = Range.clip(FourBall.D * filteredRate, -FourBall.MAX_D_POWER, FourBall.MAX_D_POWER);
        lastTime = now;
        lastRpm = rpm;
        lastTarget = target;

        // F 提供维持目标的基础功率，P 按当前偏差修正。
        feedforwardPower = FourBall.F * target;
        proportionalPower = activeP * error;
        double base = feedforwardPower + proportionalPower + derivativePower;
        // I 只积累小偏差。计算剩余功率时也要算上送料补偿，避免饱和后继续积累。
        if (validDt && Math.abs(error) <= FourBall.INTEGRAL_BAND_RPM) {
            double step = FourBall.I * error * dt;
            double requested = base + integralPower + extraPower;
            if (step > 0 && requested < ShooterConstants.MAX_POWER) {
                integralPower += Math.min(step, ShooterConstants.MAX_POWER - requested);
            } else if (step < 0 && requested > 0) {
                integralPower += Math.max(step, -requested);
            }
            integralPower = Range.clip(integralPower, -FourBall.MAX_I_POWER, FourBall.MAX_I_POWER);
        }
        base += integralPower;
        double output = Range.clip(base + extraPower, 0, ShooterConstants.MAX_POWER);
        addedPower = output - Range.clip(base, 0, ShooterConstants.MAX_POWER);
        if (extraPower > 0) {
            triggered = true;
            peakAdded = Math.max(peakAdded, addedPower);
        }
        return output;
    }

    double getExtraPower() {
        return extraPower;
    }

    double getActiveP() { return activeP; }
    double getAssistElapsedMs() { return (lastTime - feedStart) * 1000; }
    double getProportionalPower() { return proportionalPower; }
    double getIntegralPower() { return integralPower; }
    double getDerivativePower() { return derivativePower; }
    double getFeedforwardPower() { return feedforwardPower; }
    double getAddedPower() { return addedPower; }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("四球 P / I / D / F", "%.4f / %.6f / %.6f / %.6f",
                activeP, FourBall.I, FourBall.D, FourBall.F);
        telemetry.addData("I / D 功率", "%+.5f / %+.5f", integralPower, derivativePower);
        telemetry.addData("送料补偿 指令 / 实加", "%+.3f / %+.3f", extraPower, addedPower);
        if (Double.isNaN(startError)) {
            telemetry.addData("最近一次补偿", "等待送料");
        } else if (Math.abs(startError) > ShooterConstants.FEED_START_RPM) {
            telemetry.addData("最近一次补偿", "跳过，起始误差 %+.0f RPM", startError);
        } else if (triggered) {
            telemetry.addData("最近一次补偿", "已触发，实加峰值 %+.2f", peakAdded);
        } else {
            telemetry.addData("最近一次补偿", wasFeeding ? "等待补偿窗口" : "未进入补偿窗口");
        }
    }
}
