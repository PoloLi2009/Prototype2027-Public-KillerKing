package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.gate.GateConstants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterLiveTuningConstants;

import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterTuningSession;

/** One fresh A press authorizes one bounded volley. Between trials the flywheel is off. */
final class FourBallTrial {
    enum Phase { IDLE, SPINUP, OPENING, FEED, RECOVER, DONE }

    final FourBallSession session;
    final Shooter shooter;
    private final Intake intake;
    private final Gate gate;
    private boolean lastA = true, lastX = true, canSkip;
    private double started, opened, previous, stableSince, sum, squared;
    private int samples;
    Phase phase = Phase.IDLE;
    String message = "装好四球，松开 LT 后按 A";
    private double feedStarted;
    private ShooterTuningSession.Metrics metrics;
    ShooterTuningSession.Result result;

    FourBallTrial(Shooter shooter, Intake intake, Gate gate, FourBallSession session) {
        this.session = session;
        this.shooter = shooter;
        this.intake = intake;
        this.gate = gate;
        stop();
    }

    void stop() {
        intake.stop();
        gate.setOpen(false);
        shooter.stop();
        phase = session.current() == null ? Phase.DONE : Phase.IDLE;
    }

    private void retry(String reason) {
        stop();
        canSkip = true;
        message = reason + "，A 重试 / X 排除此组";
    }

    void tick(double now, Gamepad pad) {
        boolean a = pad.a && !lastA, x = pad.x && !lastX;
        lastA = pad.a;
        lastX = pad.x;
        if (phase == Phase.DONE) return;
        boolean load = pad.left_trigger > IntakeConstants.TRIGGER_DEADZONE;
        boolean reverse = pad.left_bumper;
        if (pad.b || (phase != Phase.IDLE && (load || reverse))) {
            stop();
            message = "已取消，检查余球后重新装四球";
            return;
        }
        if (phase == Phase.IDLE) {
            if (load || reverse) {
                int direction = reverse ? -1 : 1;
                intake.setPowers(direction * IntakeConstants.INTAKE_MOTOR_POWER,
                        direction * IntakeConstants.FEED_MOTOR_POWER);
                return;
            }
            intake.stop();
            if (x && canSkip) {
                session.exclude("手动排除");
                canSkip = false;
                stop();
                message = "已排除上一组";
                return;
            }
            if (!a) return;
            FourBallSession.Candidate c = session.current();
            shooter.setGains(c.p, c.i, c.d, c.f);
            shooter.setTargetRpm(session.settings.target);
            shooter.startControl(now);
            phase = Phase.SPINUP;
            previous = started = now;
            stableSince = Double.NaN;
            result = null;
            canSkip = false;
            message = "等转速稳定，B 取消";
        }

        if (now < previous || now - previous > .10) {
            retry("采样间隔异常，已停止");
            return;
        }
        previous = now;
        shooter.updateControl(now, Double.NaN);
        double rpm = shooter.getFilteredRpm(), raw = shooter.getLastRawRpm();
        if (!Double.isFinite(raw) || !Double.isFinite(rpm) || raw > session.settings.target * 1.25
                || (now - started > .5 && raw < 100)) {
            retry("编码器或转速异常，已停止");
            return;
        }
        boolean ready = Math.abs(rpm - session.settings.target) <= ShooterLiveTuningConstants.READY_TOLERANCE_RPM;
        switch (phase) {
            case SPINUP:
                if (now - started >= ShooterLiveTuningConstants.READY_TIMEOUT_SECONDS) {
                    retry("未稳定到速");
                    return;
                }
                if (!ready) {
                    stableSince = Double.NaN;
                    return;
                }
                if (!Double.isFinite(stableSince)) {
                    stableSince = now;
                    samples = 0;
                    sum = squared = 0;
                }
                sum += rpm;
                squared += rpm * rpm;
                samples++;
                if (now - stableSince >= ShooterLiveTuningConstants.READY_SECONDS) {
                    gate.setOpen(true);
                    opened = now;
                    phase = Phase.OPENING;
                }
                break;
            case OPENING:
                if (!ready) {
                    retry("开挡期间转速偏离目标");
                    return;
                }
                if (now - opened >= GateConstants.PRE_OPEN_SECONDS) {
                    double mean = sum / samples;
                    double jitter = Math.sqrt(Math.max(0, squared / samples - mean * mean));
                    feedStarted = now;
                    metrics = new ShooterTuningSession.Metrics(session.settings, mean, jitter, now);
                    metrics.sample(now, rpm);
                    intake.setPowers(IntakeConstants.FIRE_INTAKE_MOTOR_POWER,
                            IntakeConstants.FIRE_FEED_MOTOR_POWER);
                    phase = Phase.FEED;
                    message = "正在采样，B 取消";
                }
                break;
            case FEED:
            case RECOVER:
                metrics.sample(now, rpm);
                double elapsed = now - feedStarted;
                if (phase == Phase.FEED && elapsed >= session.settings.feedSeconds) {
                    intake.stop();
                    gate.setOpen(false);
                    phase = Phase.RECOVER;
                }
                if (elapsed >= session.settings.feedSeconds + session.settings.recoverySeconds) {
                    FourBallSession.Candidate tested = session.current();
                    int oldCount = tested.count;
                    stop();
                    result = metrics.finishTimedVolley();
                    message = session.finishVolley(result);
                    canSkip = tested.count == oldCount && tested.excluded == null;
                    if (canSkip) message += " / X 排除此组";
                    if (session.current() == null) phase = Phase.DONE;
                    RobotLog.ii("FourBallPIDF", "%s target=%.0f low=%.0f overshoot=%.0f recovery=%.3f %s",
                            tested.gains(), session.settings.target, result.lowest, result.overshoot,
                            result.recoveryTime, message);
                }
                break;
            default: break;
        }
    }
}
