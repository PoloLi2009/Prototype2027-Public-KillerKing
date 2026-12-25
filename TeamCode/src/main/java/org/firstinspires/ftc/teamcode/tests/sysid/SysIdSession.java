package org.firstinspires.ftc.teamcode.tests.sysid;

import org.firstinspires.ftc.teamcode.subsystems.gate.GateConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterLiveTuningConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterTuningSession;

import java.util.Locale;

/** No hardware writes here. The OpMode applies the outputs returned by each tick. */
final class SysIdSession {
    enum Phase { IDLE, RAMP, COAST, STEP, CAPTURED, READY, SPIN, OPEN, FEED, RECOVER, DONE }
    final ShooterTuningSession.Settings settings;
    final int[] counts = new int[3];
    final double[] scores = new double[3], gains = new double[3];
    final boolean[] rejected = new boolean[3];
    Phase phase = Phase.IDLE;
    FlywheelModel model;
    FlywheelModel.Capture capture;
    ShooterTuningSession.Result last;
    String status = "清空通道，按住 A 完成空载采集";
    double power, filtered, minBattery, fullSeconds;
    boolean gate;
    int intake, index, pass, winner = -1;
    private boolean lastA = true, lastX = true, lastY = true;
    private double previous = Double.NaN, started, stable, rampVoltage, opened, feedTime;
    private double sum, squares;
    private int samples;
    private ShooterTuningSession.Metrics metrics;

    SysIdSession(ShooterTuningSession.Settings settings) {
        this.settings = settings;
        if (settings.target < 2500 || settings.target > 4000)
            throw new IllegalArgumentException("SysId 目标范围 2500–4000 RPM");
    }

    boolean emptyRun() { return phase == Phase.RAMP || phase == Phase.COAST || phase == Phase.STEP; }
    boolean loadedRun() { return phase == Phase.SPIN || phase == Phase.OPEN || phase == Phase.FEED || phase == Phase.RECOVER; }

    private void off() {
        power = 0;
        intake = 0;
        gate = false;
    }

    private void abort(String reason) {
        off();
        if (emptyRun()) {
            capture = null;
            phase = Phase.IDLE;
        } else if (loadedRun()) phase = Phase.READY;
        status = reason;
    }

    void tick(double now, double rpm, double battery, boolean a, boolean x, boolean y,
              boolean cancel, boolean load, boolean reverse) {
        boolean start = a && !lastA, fit = x && !lastX, shoot = y && !lastY;
        lastA = a;
        lastX = x;
        lastY = y;
        double dt = now - previous;
        previous = now;
        double previousPower = power;
        off();
        if (phase == Phase.DONE) return;
        if (cancel || (emptyRun() && !a) || ((emptyRun() || loadedRun()) && (load || reverse))) {
            abort("已取消，检查通道后重试");
            return;
        }
        if (!Double.isFinite(now) || !Double.isFinite(battery) || battery < 10 || battery > 16) {
            abort("电压异常，检查 Hub 电压传感器和电池");
            return;
        }
        if (!Double.isFinite(rpm) || rpm < -100 || rpm > 4600) {
            abort("转速超限或方向错误，已停机");
            return;
        }
        if ((emptyRun() || loadedRun()) && (!(dt > 0) || dt > .10)) {
            abort("采样中断，已停机");
            return;
        }

        if (emptyRun()) {
            identify(now, dt, rpm, previousPower * battery, battery);
        } else if (loadedRun()) {
            validate(now, dt, rpm, battery);
        } else if (phase == Phase.READY) {
            if (load || reverse) {
                intake = reverse ? -1 : 1;
            } else if (shoot && !a && !x) {
                if (rpm > 100) {
                    status = "等待飞轮停稳，再按 Y";
                    return;
                }
                if (model.volts(settings.target, settings.target, 0) >= battery) {
                    status = "电压余量不足，不能验证";
                    return;
                }
                phase = Phase.SPIN;
                started = now;
                filtered = rpm;
                minBattery = battery;
                fullSeconds = 0;
                stable = Double.NaN;
                last = null;
                status = "等待稳定，B 取消";
            }
        } else if (start && !load && !reverse && !x && !y) {
            if (Math.abs(rpm) > 50) {
                status = "等飞轮停稳后重新按住 A";
                return;
            }
            capture = new FlywheelModel.Capture();
            phase = Phase.RAMP;
            started = now;
            status = "空载缓慢升压，继续按住 A";
        } else if (phase == Phase.CAPTURED && fit && !a) {
            try {
                model = capture.fit(ShooterConstants.FILTER_TIME_CONSTANT_SECONDS, settings.target);
                gains[0] = model.kP;
                gains[1] = model.kP * .8;
                gains[2] = Math.min(model.maxP, model.kP * 1.2);
                if (gains[2] <= gains[0] * 1.01) gains[2] = model.kP * .6;
                phase = Phase.READY;
                status = "拟合完成，手动瞄准后每轮装四球";
            } catch (IllegalArgumentException e) {
                status = e.getMessage();
                phase = Phase.IDLE;
            }
        }
    }

    private void identify(double now, double dt, double rpm, double volts, double battery) {
        double elapsed = now - started;
        if (phase == Phase.COAST) {
            if (Math.abs(rpm) > 50) stable = Double.NaN;
            else if (!Double.isFinite(stable)) stable = now;
            if (now - stable >= .30) {
                phase = Phase.STEP;
                started = now;
                capture.newSegment();
                power = rampVoltage / battery;
                status = "空载阶跃，继续按住 A";
            } else if (elapsed > 15) abort("滑行超时，请检查编码器");
            return;
        }
        boolean step = phase == Phase.STEP;
        if (volts > 0) capture.add(step, dt, rpm, volts);
        if (rpm < 100 && elapsed > (step ? .45 : 2.5)) {
            abort("无有效转速反馈，请检查编码器");
        } else if (!step) {
            rampVoltage = Math.min(9.0, .6 + elapsed);
            if (elapsed >= 9.5 || rpm >= 4200) {
                phase = Phase.COAST;
                stable = Double.NaN;
                started = now;
                status = "等待停稳，继续按住 A";
            } else power = rampVoltage / battery;
        } else if (elapsed >= 3.5 || rpm >= 4350) {
            phase = Phase.CAPTURED;
            status = "采集完成，松开 A 后按 X 拟合";
        } else power = rampVoltage / battery;
    }

    private void validate(double now, double dt, double rpm, double battery) {
        if (now - started > .5 && rpm < 100) {
            abort("编码器掉线或飞轮堵转，已停止");
            return;
        }
        minBattery = Math.min(minBattery, battery);
        filtered += dt / (ShooterConstants.FILTER_TIME_CONSTANT_SECONDS + dt) * (rpm - filtered);
        double request = model.volts(settings.target, filtered, gains[index]);
        power = Math.max(0, Math.min(1, request / battery));
        boolean ready = Math.abs(settings.target - filtered) <= ShooterLiveTuningConstants.READY_TOLERANCE_RPM;
        if (phase == Phase.SPIN) {
            if (now - started >= ShooterLiveTuningConstants.READY_TIMEOUT_SECONDS) {
                off();
                rejected[index] = true;
                status = "无法稳定到速，已排除该组，未送料";
                advance();
            } else if (!ready) stable = Double.NaN;
            else {
                if (!Double.isFinite(stable)) {
                    stable = now;
                    samples = 0;
                    sum = squares = 0;
                }
                sum += filtered;
                squares += filtered * filtered;
                samples++;
                if (now - stable >= ShooterLiveTuningConstants.READY_SECONDS) {
                    gate = true;
                    opened = now;
                    phase = Phase.OPEN;
                }
            }
            return;
        }
        if (phase == Phase.OPEN) {
            if (!ready) {
                abort("开挡期间掉速，未送料，请重试");
                return;
            }
            gate = true;
            if (now - opened < GateConstants.PRE_OPEN_SECONDS) return;
            double mean = sum / samples;
            double jitter = Math.sqrt(Math.max(0, squares / samples - mean * mean));
            metrics = new ShooterTuningSession.Metrics(settings, mean, jitter, now);
            feedTime = now;
            phase = Phase.FEED;
            status = "按整轮曲线评分，B 取消";
        }
        metrics.sample(now, filtered);
        double elapsed = now - feedTime;
        if (power >= .999) fullSeconds += dt;
        if (elapsed < settings.feedSeconds) {
            intake = 1;
            gate = true;
        } else if (elapsed < settings.feedSeconds + settings.recoverySeconds) {
            phase = Phase.RECOVER;
        } else {
            off();
            last = metrics.finishTimedVolley();
            if (!last.valid) {
                abort(last.reason);
                return;
            }
            if (last.overshoot > settings.maxOvershoot) {
                rejected[index] = true;
                status = "过冲超限，排除第 " + (index + 1) + " 组";
            } else {
                // Same timed score as Four Ball PIDF Tuner. No threshold on the number of dips.
                double score = last.score + .20 * Math.max(0, settings.target - last.lowest);
                scores[index] += score;
                counts[index]++;
                status = String.format(Locale.US, "上轮第 %d 组 %.1f 分", index + 1, score);
            }
            advance();
        }
    }

    // Alternate forward and reverse passes to balance battery drift.
    private void advance() {
        phase = Phase.READY;
        do {
            int next = index + (pass % 2 == 0 ? 1 : -1);
            if (next >= 0 && next < gains.length) index = next;
            else pass++;
            if (pass == settings.minimumVolleys) {
                phase = Phase.DONE;
                for (int k = 0; k < gains.length; k++) {
                    if (!rejected[k] && counts[k] == pass && (winner < 0 || scores[k] < scores[winner]))
                        winner = k;
                }
                if (winner >= 0 && !rejected[0] && scores[winner] >= scores[0]
                        * (1 - ShooterLiveTuningConstants.BASELINE_IMPROVEMENT_FRACTION)) winner = 0;
                return;
            }
        } while (rejected[index]);
    }
}
