package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.FtcDashboard;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.logging.LogRow;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants.Gain;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants.SysId;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Locale;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public final class Shooter extends SubsystemBase {
    private final DcMotorEx encoderMotor;
    private final DcMotorEx followerMotor;
    private final List<VoltageSensor> voltageSensors;   // only read for the shot log, not for control
    private DoubleSupplier shotLogVoltage = this::readBatteryVoltage;
    private final EnumMap<Gain, Double> gains = new EnumMap<>(Gain.class);
    private boolean fixedGains;                   // true after setGains(): stop reading the Dashboard gains
    private boolean gainsValid = true;
    private Gain selectedGain = Gain.P;
    private double targetRpm = ShooterConstants.INITIAL_RPM;
    private double fixedRpm = ShooterConstants.INITIAL_RPM;
    private double rpmTrim;
    private boolean distanceRpmEnabled;
    private final DistanceRpmTarget distanceTarget = new DistanceRpmTarget();
    private double lastDistanceBaseRpm = Double.NaN;
    private double requestedRpm = ShooterConstants.INITIAL_RPM;
    private double filteredRpm;
    private boolean filterPrimed;                 // false until the first update after startControl()
    private double lastRawRpm;
    private double lastTime;
    private double power;
    private double powerOverride = Double.NaN;
    private double integralPower;
    private boolean hasPreviousFeedbackSample;
    private boolean readyToFeed;                  // |error| <= FEED_START_RPM (always in manual mode)
    private boolean manual;
    private enum Control { PIDF, SYS_ID, FOUR_BALL }
    private Control control = Control.PIDF;
    private final FourBallControl fourBall = new FourBallControl();
    private BooleanSupplier isFeedingShot = () -> false;
    private boolean feedbackFault;
    private double feedbackStartedAt = Double.NaN;
    private boolean flywheelEnabled = true;
    private double manualPower = ShooterConstants.INITIAL_MANUAL_POWER;

    // Shot log: filtered RPM of the last SHOT_WINDOW_SECONDS, the shot in progress and the last volley.
    private static final String LOG_TAG = "Shooter";
    private static final int SHOT_WINDOW_SIZE = 32;
    private final double[] windowTime = new double[SHOT_WINDOW_SIZE];
    private final double[] windowRpm = new double[SHOT_WINDOW_SIZE];
    private int windowCount;
    private int windowNext;
    private boolean inShot;
    private double shotStartTime;
    private double shotTargetRpm;
    private double shotBeforeRpm;
    private double shotLowestRpm;
    private double lastShotTime = Double.NEGATIVE_INFINITY;
    private int volleyNumber;
    private int shotInVolley;
    private int feedShotCount;
    private double nextFeedShotTime = Double.POSITIVE_INFINITY;
    private final List<Shot> volley = new ArrayList<>();

    private static final class Shot {
        final double targetRpm, beforeRpm, dipRpm, sincePreviousS;

        Shot(double targetRpm, double beforeRpm, double dipRpm, double sincePreviousS) {
            this.targetRpm = targetRpm;
            this.beforeRpm = beforeRpm;
            this.dipRpm = dipRpm;
            this.sincePreviousS = sincePreviousS;
        }
    }

    public Shooter(HardwareMap hardwareMap) {
        for (Gain gain : Gain.values()) {
            gains.put(gain, 0.0);
        }
        readDashboardGains();
        encoderMotor = hardwareMap.get(DcMotorEx.class, ShooterConstants.ENCODER_MOTOR_NAME);
        followerMotor = hardwareMap.get(DcMotorEx.class, ShooterConstants.FOLLOWER_MOTOR_NAME);
        for (DcMotorEx motor : new DcMotorEx[]{encoderMotor, followerMotor}) {
            motor.setMode(ShooterConstants.MOTOR_RUN_MODE);
            motor.setZeroPowerBehavior(ShooterConstants.ZERO_POWER_BEHAVIOR);
        }
        encoderMotor.setDirection(ShooterConstants.ENCODER_MOTOR_DIRECTION);
        voltageSensors = hardwareMap.getAll(VoltageSensor.class);
    }

    public void startControl(double now) {
        lastTime = now;
        feedbackStartedAt = Double.NaN;
        fourBall.reset();
        distanceTarget.reset(targetRpm);
        lastDistanceBaseRpm = Double.NaN;
        resetFeedback();
        filterPrimed = false;                             // start the filter at the first reading
        readyToFeed = false;
        inShot = false;
        windowCount = 0;
    }

    public void adjustRpm(int direction) {
        double change = direction * ShooterConstants.RPM_STEP;
        if (distanceRpmEnabled) {
            double adjustedRpm = Range.clip(targetRpm + change, ShooterConstants.MIN_RPM, ShooterConstants.MAX_RPM);
            rpmTrim += adjustedRpm - targetRpm;
            targetRpm = adjustedRpm;
            distanceTarget.reset(targetRpm); // Explicit D-pad trim keeps its immediate 25 RPM response.
        } else {
            fixedRpm = Range.clip(fixedRpm + change, ShooterConstants.MIN_RPM, ShooterConstants.MAX_RPM);
        }
    }

    public void toggleDistanceRpm() {
        distanceRpmEnabled = !distanceRpmEnabled;
        distanceTarget.reset(targetRpm);
        lastDistanceBaseRpm = Double.NaN;
        resetFeedback();
    }

    /**
     * Sets the fixed-mode flywheel target (used by autonomous); the TeleOp keeps using the D-pad
     * steps. {@link #updateControl} copies it into the target while distance RPM is off.
     */
    public void setTargetRpm(double rpm) {
        fixedRpm = Range.clip(rpm, ShooterConstants.MIN_RPM, ShooterConstants.MAX_RPM);
        if (!distanceRpmEnabled) {
            targetRpm = fixedRpm;
        }
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    /** Unsmooth distance-table request, for comparison with the target actually passed to PIDF. */
    public double getRequestedRpm() { return requestedRpm; }

    public double getFilteredRpm() {
        return filteredRpm;
    }

    /** Kept for existing callers; table mode has no far-X RPM boost. */
    public boolean isFarXBoostActive() {
        return false;
    }

    public void updateControl(double now, double hiveDistanceCm) {
        updateControl(now, hiveDistanceCm, Double.NaN, Double.NaN);
    }

    public void updateControl(double now, double hiveDistanceCm, double targetDeltaXInches) {
        updateControl(now, hiveDistanceCm, targetDeltaXInches, Double.NaN);
    }

    public void updateControl(double now, double hiveDistanceCm, double targetDeltaXInches,
                              double robotYInches) {
        if (!fixedGains) {
            readDashboardGains();
        }
        double elapsed = now - lastTime;
        double dt = Math.max(elapsed, ShooterConstants.MIN_CONTROL_DT_SECONDS);
        lastTime = now;
        if (distanceRpmEnabled) {
            double[][] points = validatedShotPoints();
            if (points == null) {
                targetRpm = requestedRpm = 0;
                distanceTarget.reset(0);
                resetFeedback();
                stop();
                return;
            }
            if (Double.isFinite(hiveDistanceCm) && hiveDistanceCm >= 0) {
                lastDistanceBaseRpm = rpmForDistance(hiveDistanceCm, points);
            }
            // A brief loss of distance holds the last table value, or the fixed target initially.
            double baseRpm = Double.isFinite(lastDistanceBaseRpm) ? lastDistanceBaseRpm : fixedRpm;
            requestedRpm = Range.clip(baseRpm + rpmTrim, ShooterConstants.MIN_RPM, ShooterConstants.MAX_RPM);
            targetRpm = distanceTarget.update(requestedRpm, elapsed);
        } else {
            targetRpm = requestedRpm = fixedRpm;
        }

        double rawRpm = readRawRpm();
        lastRawRpm = rawRpm;
        if (control != Control.PIDF && !manual && flywheelEnabled && !validFeedback(now, rawRpm)) {
            feedbackFault = true;
            toggleFlywheel(); // 关闭后保持停机，检查编码器后由主操 A 重新开启。
            return;
        }
        double previousRpm = filteredRpm;
        if (filterPrimed) {
            // First-order low-pass by time constant: the same lag whatever the loop time.
            filteredRpm += dt / (ShooterConstants.FILTER_TIME_CONSTANT_SECONDS + dt) * (rawRpm - filteredRpm);
        } else {
            // A stale value (from before a pause, or 0 at the first start) would make P see a false
            // error for the first loops; resetFeedback() already makes the first derivative 0.
            filteredRpm = rawRpm;
            filterPrimed = true;
        }
        if (!flywheelEnabled) {
            readyToFeed = false;
            inShot = false;
            windowCount = 0;
            resetFeedback();
            setPower(0);
            return;
        }
        double error = targetRpm - filteredRpm;
        updateReadyToFeed(error);
        detectShot(now);
        if (manual) {
            setPower(manualPower);
            return;
        }
        if (control == Control.FOUR_BALL) {
            setPower(fourBall.power(now, isFeedingShot.getAsBoolean(), targetRpm, filteredRpm));
            return;
        }
        if (control == Control.SYS_ID) {
            // 与 SysId 带球验证使用相同的滤波和标称 12 V。kA 只参与选增益。
            double volts = SysId.KS + SysId.KV * targetRpm + SysId.KP * error;
            setPower(targetRpm > 0 ? Range.clip(volts / SysId.NOMINAL_VOLTS, 0, 1) : 0);
            return;
        }
        // Plain PIDF. Differentiate the measured RPM so a setpoint step does not kick the output.
        double derivative = hasPreviousFeedbackSample ? (previousRpm - filteredRpm) / dt : 0;
        hasPreviousFeedbackSample = true;
        double basePower = gains.get(Gain.F) * targetRpm
                + gains.get(Gain.P) * error + gains.get(Gain.D) * derivative;
        // The integral only grows while the output has room left (anti-windup).
        double integralStep = gains.get(Gain.I) * error * dt;
        double requestedPower = basePower + integralPower;
        if (integralStep > 0 && requestedPower < ShooterConstants.MAX_POWER) {
            integralPower += Math.min(integralStep, ShooterConstants.MAX_POWER - requestedPower);
        } else if (integralStep < 0 && requestedPower > ShooterConstants.MIN_POWER) {
            integralPower += Math.max(integralStep, ShooterConstants.MIN_POWER - requestedPower);
        }
        double outputRange = ShooterConstants.MAX_POWER - ShooterConstants.MIN_POWER;
        integralPower = Range.clip(integralPower, -outputRange, outputRange);
        double output = Range.clip(basePower + integralPower, ShooterConstants.MIN_POWER, ShooterConstants.MAX_POWER);
        setPower(Double.isNaN(powerOverride) ? output : powerOverride);
    }

    private void updateReadyToFeed(double error) {
        readyToFeed = manual || Math.abs(error) <= ShooterConstants.FEED_START_RPM;
    }

    private boolean validFeedback(double now, double rpm) {
        if (!Double.isFinite(rpm) || rpm < -100 || rpm > SysId.MAX_RAW_RPM) return false;
        if (Double.isNaN(feedbackStartedAt) || targetRpm < 100) feedbackStartedAt = now;
        return now - feedbackStartedAt <= SysId.STARTUP_SECONDS || rpm >= 100;
    }

    /**
     * Measured-speed status for telemetry. TeleOp feeding does not wait on this value.
     * False while disabled or before the first control sample, true in manual power mode.
     */
    public boolean isReadyToFeed() {
        return readyToFeed;
    }

    // ---------------------------------------------------------------- shot log

    /** Count only new dips during this feed. Preserve the speed filter and PID state. */
    public void beginFeedShotCount() {
        feedShotCount = 0;
        nextFeedShotTime = lastTime;
        inShot = false;
        windowTime[0] = lastTime;
        windowRpm[0] = filteredRpm;
        windowNext = windowCount = 1;
    }

    /** Estimated balls out, based on completed dips in the 00 flywheel speed. */
    public int getFeedShotCount() {
        return feedShotCount;
    }

    public void endFeedShotCount() {
        nextFeedShotTime = Double.POSITIVE_INFINITY;
    }

    private void detectShot(double now) {
        if (inShot) {
            shotLowestRpm = Math.min(shotLowestRpm, filteredRpm);
            if (filteredRpm < shotLowestRpm + ShooterConstants.SHOT_REARM_RPM) return;
            finishShot();
            windowCount = 0;                      // the RPM before this shot must not start another
        }
        windowTime[windowNext] = now;
        windowRpm[windowNext] = filteredRpm;
        windowNext = (windowNext + 1) % SHOT_WINDOW_SIZE;
        windowCount = Math.min(windowCount + 1, SHOT_WINDOW_SIZE);
        double highest = Double.NEGATIVE_INFINITY;
        for (int k = 1; k <= windowCount; k++) {
            int i = Math.floorMod(windowNext - k, SHOT_WINDOW_SIZE);
            if (now - windowTime[i] > ShooterConstants.SHOT_WINDOW_SECONDS) break;
            highest = Math.max(highest, windowRpm[i]);
        }
        if (targetRpm > 0 && highest - filteredRpm >= ShooterConstants.SHOT_DROP_RPM
                && targetRpm - filteredRpm >= ShooterConstants.SHOT_BELOW_TARGET_RPM) {
            inShot = true;
            shotStartTime = now;
            shotTargetRpm = targetRpm;
            shotBeforeRpm = highest;
            shotLowestRpm = filteredRpm;
        }
    }

    private void finishShot() {
        inShot = false;
        // A second trough during one ball's recovery must not count as another launch.
        if (shotStartTime >= nextFeedShotTime) {
            feedShotCount++;
            nextFeedShotTime = shotStartTime + ShooterConstants.MIN_FEED_SHOT_INTERVAL_SECONDS;
        }
        double sincePrevious = shotStartTime - lastShotTime;
        if (!(sincePrevious <= ShooterConstants.VOLLEY_GAP_SECONDS)) {
            volley.clear();
            volleyNumber++;
            shotInVolley = 0;
            sincePrevious = Double.NaN;
        }
        lastShotTime = shotStartTime;
        shotInVolley++;
        Shot shot = new Shot(shotTargetRpm, shotBeforeRpm, shotBeforeRpm - shotLowestRpm, sincePrevious);
        if (volley.size() >= ShooterConstants.SHOTS_SHOWN) volley.remove(0);
        volley.add(shot);
        RobotLog.ii(LOG_TAG, "volley %d shot %d: target %.0f, before %.0f (%+.0f), dip %.0f, %s, %.2f V, I %+.3f",
                volleyNumber, shotInVolley, shot.targetRpm, shot.beforeRpm, shot.beforeRpm - shot.targetRpm,
                shot.dipRpm, Double.isNaN(sincePrevious) ? "first"
                        : String.format(Locale.US, "%.0f ms after previous", sincePrevious * 1000),
                shotLogVoltage.getAsDouble(), integralPower);
    }

    // 手动程序复用后台读数，掉速检测时不用再等一次 Hub 通信。
    public void useLogVoltage(DoubleSupplier cachedVoltage) {
        shotLogVoltage = cachedVoltage;
    }

    /** The lowest valid hub battery reading, NaN without one. Never used for control. */
    public double readBatteryVoltage() {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : voltageSensors) {
            try {
                double volts = sensor.getVoltage();
                if (volts > 0) lowest = Math.min(lowest, volts);
            } catch (RuntimeException ignored) { /* 继续检查另一块 Hub */ }
        }
        return Double.isInfinite(lowest) ? Double.NaN : lowest;
    }

    /** Reads the flywheel encoder now. updateControl() reads it itself every loop. */
    public double readRawRpm() {
        return encoderMotor.getVelocity() * 60.0 / ShooterConstants.TICKS_PER_REVOLUTION;
    }

    /** Raw signed ticks/s at port 01. Only diagnostics read it; flywheel feedback stays on 00. */
    public double readPort01EncoderVelocity() {
        return followerMotor.getVelocity();
    }

    /** The unfiltered RPM read by the last updateControl(). */
    public double getLastRawRpm() {
        return lastRawRpm;
    }

    /** The power sent to the flywheel last. */
    public double getPower() {
        return power;
    }

    /** Open-loop flywheel power for tuning. The next updateControl() sends its own output again. */
    public void setOpenLoopPower(double power) {
        setPower(Range.clip(power, ShooterConstants.MIN_POWER, ShooterConstants.MAX_POWER));
    }

    /**
     * Makes updateControl() send {@code power} instead of its output while it keeps filtering and
     * integrating (the tuner brakes the flywheel this way, like a ball taking energy). NaN clears it.
     */
    public void setPowerOverride(double power) {
        powerOverride = Double.isNaN(power) ? Double.NaN
                : Range.clip(power, ShooterConstants.MIN_POWER, ShooterConstants.MAX_POWER);
    }

    /** Uses these gains instead of ShooterDashboardConstants from now on (the tuner's candidates). */
    public void setGains(double p, double i, double d, double f) {
        control = Control.PIDF;
        fixedGains = true;
        gains.put(Gain.P, p);
        gains.put(Gain.I, i);
        gains.put(Gain.D, d);
        gains.put(Gain.F, f);
        resetFeedback();
    }

    private static double[][] validatedShotPoints() {
        double[][] points = ShooterConstants.shotPoints;
        if (points == null || points.length < 2) return null;
        for (int i = 0; i < points.length; i++) {
            double[] point = points[i];
            if (point == null || point.length != 2
                    || !Double.isFinite(point[0]) || point[0] <= 0
                    || !Double.isFinite(point[1]) || point[1] <= ShooterConstants.MIN_RPM
                    || point[1] > ShooterConstants.MAX_RPM
                    || (i > 0 && point[0] <= points[i - 1][0])) return null;
        }
        return points;
    }

    /** Linear interpolation between measured points; hold the endpoint outside the table. */
    private static double rpmForDistance(double distanceCm, double[][] points) {
        if (distanceCm <= points[0][0]) return points[0][1];
        for (int i = 1; i < points.length; i++) {
            if (distanceCm <= points[i][0]) {
                double fraction = (distanceCm - points[i - 1][0]) / (points[i][0] - points[i - 1][0]);
                return points[i - 1][1] + fraction * (points[i][1] - points[i - 1][1]);
            }
        }
        return points[points.length - 1][1];
    }

    /**
     * Takes the gains from ShooterDashboardConstants without clearing the feedback. If one of them is
     * negative or not a number, all four keep their last valid values.
     */
    private void readDashboardGains() {
        double p = ShooterDashboardConstants.P;
        double i = ShooterDashboardConstants.I;
        double d = ShooterDashboardConstants.D;
        double f = ShooterDashboardConstants.F;
        gainsValid = Double.isFinite(p) && Double.isFinite(i) && Double.isFinite(d) && Double.isFinite(f)
                && p >= 0 && i >= 0 && d >= 0 && f >= 0;
        if (!gainsValid) {
            return;
        }
        if (gains.get(Gain.I) != i) {
            integralPower = 0;
        }
        gains.put(Gain.P, p);
        gains.put(Gain.I, i);
        gains.put(Gain.D, d);
        gains.put(Gain.F, f);
    }

    /** False while ShooterDashboardConstants holds a gain that is negative or not a number. */
    public boolean areGainsValid() {
        return gainsValid;
    }

    public void selectGain(int direction) {
        Gain[] gainOptions = Gain.values();
        selectedGain = gainOptions[Math.floorMod(selectedGain.ordinal() + direction, gainOptions.length)];
    }

    /** Steps the selected gain in ShooterDashboardConstants; the next updateControl() uses it. */
    public void adjustSelectedGain(int direction) {
        if (control != Control.PIDF) return;
        double step = selectedGain.step;
        long ticks = Math.round(gains.get(selectedGain) / step);
        ShooterDashboardConstants.set(selectedGain, Math.max(0, ticks + direction) * step);
        FtcDashboard.getInstance().updateConfig();        // show the new value on the web page
    }

    public void toggleFlywheel() {
        flywheelEnabled = !flywheelEnabled;
        fourBall.reset();
        feedbackStartedAt = Double.NaN;
        if (flywheelEnabled) feedbackFault = false;
        resetFeedback();
        filterPrimed = false;
        readyToFeed = false;
        inShot = false;
        windowCount = 0;
        if (!flywheelEnabled) {
            setPower(0);
        }
    }

    public boolean isFlywheelEnabled() {
        return flywheelEnabled;
    }

    /** 只由手动比赛和 Tuning 入口调用，自动程序继续使用原 PIDF。 */
    public void useFourBallControl(BooleanSupplier feeding) {
        isFeedingShot = feeding;
        selectControl(Control.FOUR_BALL);
    }

    public void toggleFourBall() {
        selectControl(isFourBallEnabled() ? Control.PIDF : Control.FOUR_BALL);
    }

    public void toggleSysId() {
        selectControl(isSysIdEnabled() ? Control.PIDF : Control.SYS_ID);
    }

    // 切换时保留当前目标和测速滤波，清掉旧积分和未完成的掉速记录。
    private void selectControl(Control next) {
        if (manual || fixedGains) return;
        control = next;
        fourBall.reset();
        feedbackStartedAt = Double.NaN;
        resetFeedback();
        readyToFeed = false;
        inShot = false;
        windowCount = 0;
        lastShotTime = Double.NEGATIVE_INFINITY;
        volley.clear();
    }

    public boolean isSysIdEnabled() {
        return control == Control.SYS_ID;
    }

    public boolean isFourBallEnabled() {
        return control == Control.FOUR_BALL;
    }

    public boolean hasFeedbackFault() {
        return feedbackFault;
    }

    public boolean isManualPower() {
        return manual;
    }

    public void toggleManualPower() {
        if (isSysIdEnabled()) return;
        manual = !manual;
        fourBall.reset();
        feedbackStartedAt = Double.NaN;
        resetFeedback();
    }

    public void adjustManualPower(int direction) {
        manualPower = Range.clip(manualPower + direction * ShooterConstants.MANUAL_POWER_STEP,
                0, ShooterConstants.MAX_POWER);
    }

    private void resetFeedback() {
        integralPower = 0;
        hasPreviousFeedbackSample = false;
        fourBall.resetFeedback();
    }

    public void stop() {
        fourBall.reset();
        setPower(0);
    }

    // 直接保存本轮控制用过的读数，避免为日志重复读编码器。
    public void addLogData(LogRow row) {
        row.put("shooter_raw_rpm", lastRawRpm);
        row.put("shooter_rpm", filteredRpm);
        row.put("shooter_target_rpm", targetRpm);
        row.put("shooter_requested_rpm", requestedRpm);
        row.put("shooter_error_rpm", targetRpm - filteredRpm);
        row.put("shooter_power", power);
        row.put("assist_cmd", fourBall.getExtraPower());
        row.put("assist_added", fourBall.getAddedPower());
        row.put("assist_elapsed_ms", fourBall.getAssistElapsedMs());
        row.put("shooter_enabled", flywheelEnabled);
        row.put("shooter_ready", readyToFeed);
        row.put("shooter_fault", feedbackFault);
        row.put("shooter_mode", manual ? "MANUAL" : control.name());
        row.put("use_table", distanceRpmEnabled);
        row.put("trim_rpm", distanceRpmEnabled ? rpmTrim : 0);
        row.put("integral_power", isFourBallEnabled() ? fourBall.getIntegralPower() : integralPower);
        row.put("four_ball_p_power", fourBall.getProportionalPower());
        row.put("four_ball_d_power", fourBall.getDerivativePower());
        row.put("four_ball_f_power", fourBall.getFeedforwardPower());
        row.put("manual_power", manualPower);
        row.put("pidf_p", gains.get(Gain.P));
        row.put("pidf_i", gains.get(Gain.I));
        row.put("pidf_d", gains.get(Gain.D));
        row.put("pidf_f", gains.get(Gain.F));
        row.put("pidf_valid", gainsValid);
        row.put("four_ball_p", fourBall.getActiveP());
        row.put("four_ball_i", ShooterConstants.FourBall.I);
        row.put("four_ball_d", ShooterConstants.FourBall.D);
        row.put("four_ball_f", ShooterConstants.FourBall.F);
        row.put("dip_active", inShot);
        row.put("dip_volley", volleyNumber);
        row.put("dip_index", shotInVolley);
        row.put("last_dip_rpm", volley.isEmpty() ? Double.NaN : volley.get(volley.size() - 1).dipRpm);
    }

    public void addTelemetry(Telemetry telemetry) {
        if (!fixedGains) {
            readDashboardGains();                         // also follows web edits during INIT
        }
        telemetry.addData("飞轮开关 (A/叉)", flywheelEnabled ? "开启" : "关闭");
        if (feedbackFault) telemetry.addLine("测速异常已停飞轮，松 RT，检查编码器后按主操 A");
        telemetry.addData("Shooter 目标 RPM", "%.0f", targetRpm);
        if (distanceRpmEnabled) {
            // The D-pad left/right offset added to the interpolated shooting-table RPM.
            telemetry.addData("Shooter RPM 微调", "%+.0f", rpmTrim);
            telemetry.addData("射击表原始 / 平滑目标 RPM", "%.0f / %.0f", requestedRpm, targetRpm);
        }
        telemetry.addData("Shooter 实际 RPM", "%.0f", filteredRpm);
        telemetry.addData("Shooter 功率", "%.3f", power);
        if (manual) {
            telemetry.addData("手动功率", "%.3f", manualPower);
        } else if (isFourBallEnabled()) {
            fourBall.addTelemetry(telemetry);
            telemetry.addData("可送球", readyToFeed ? "是" : "等转速");
        } else if (isSysIdEnabled()) {
            telemetry.addData("SysId 2  kS / kV / kP", "%.5f / %.8f / %.8f", SysId.KS, SysId.KV, SysId.KP);
            telemetry.addData("可送球", readyToFeed ? "是" : "等转速");
        } else {
            telemetry.addData("P / I / D / F", "%.6f / %.6f / %.6f / %.6f%s",
                    gains.get(Gain.P), gains.get(Gain.I), gains.get(Gain.D), gains.get(Gain.F),
                    gainsValid ? "" : "（Dashboard 参数无效，沿用上次）");
            telemetry.addData("Shooter 积分 / 可送球", "%+.3f / %s", integralPower, readyToFeed ? "是" : "等转速");
        }
        addShotTelemetry(telemetry);
    }

    /** The last volley: each ball's RPM error just before it (filtered peak - target) and its dip. */
    private void addShotTelemetry(Telemetry telemetry) {
        if (volley.isEmpty()) {
            telemetry.addData("上一轮出手", "还没有检测到射球");
            return;
        }
        StringBuilder errors = new StringBuilder();
        StringBuilder gaps = new StringBuilder();
        for (Shot shot : volley) {
            errors.append(String.format(Locale.US, " %+.0f/%.0f", shot.beforeRpm - shot.targetRpm, shot.dipRpm));
            if (!Double.isNaN(shot.sincePreviousS)) {
                gaps.append(String.format(Locale.US, " %.2f", shot.sincePreviousS));
            }
        }
        telemetry.addData("上一轮出手 误差/掉速 RPM", "第 %d 轮%s", volleyNumber, errors);
        if (gaps.length() > 0) telemetry.addData("上一轮出手 球间隔 s", gaps.toString().trim());
    }

    public void addTuningTelemetry(Telemetry telemetry) {
        String rpmMode = distanceRpmEnabled ? "按射击表" : "固定 RPM";
        String controller = isFourBallEnabled() ? "四球 PIDF" : isSysIdEnabled() ? "SysId 第 2 组" : "原 PIDF";
        telemetry.addData("飞轮模式", manual ? "手动功率" : controller + " / " + rpmMode);
        if (control == Control.PIDF) {
            telemetry.addData("手动设定功率", "%.3f", manualPower);
            telemetry.addData("当前选择", selectedGain.name());
        }
    }

    private void setPower(double power) {
        this.power = power;
        encoderMotor.setPower(-power);
        followerMotor.setPower(power);
    }
}
