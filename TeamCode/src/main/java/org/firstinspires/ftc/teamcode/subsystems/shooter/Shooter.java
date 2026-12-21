package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.FtcDashboard;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants.Gain;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Locale;

public final class Shooter extends SubsystemBase {
    private final DcMotorEx encoderMotor;
    private final DcMotorEx followerMotor;
    private final List<VoltageSensor> voltageSensors;   // only read for the shot log, not for control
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
    private boolean flywheelEnabled = true;
    private double manualPower = ShooterConstants.INITIAL_MANUAL_POWER;
    private boolean farXBoostInitialized;
    private boolean farXBoostActive;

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
        distanceTarget.reset(targetRpm);
        lastDistanceBaseRpm = Double.NaN;
        farXBoostInitialized = false;
        farXBoostActive = false;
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
        farXBoostInitialized = false;
        farXBoostActive = false;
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

    /** Unsmooth distance-curve request, for comparison with the target actually passed to PIDF. */
    public double getRequestedRpm() { return requestedRpm; }

    public double getFilteredRpm() {
        return filteredRpm;
    }

    public boolean isFarXBoostActive() {
        return farXBoostActive;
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
            if (Double.isFinite(targetDeltaXInches)) {
                double absDeltaX = Math.abs(targetDeltaXInches);
                double halfBand = ShooterConstants.FAR_X_HYSTERESIS_INCHES / 2.0;
                if (!farXBoostInitialized) {
                    farXBoostActive = absDeltaX > ShooterConstants.FAR_X_THRESHOLD_INCHES;
                    farXBoostInitialized = true;
                } else if (!farXBoostActive
                        && absDeltaX > ShooterConstants.FAR_X_THRESHOLD_INCHES + halfBand) {
                    farXBoostActive = true;
                } else if (farXBoostActive
                        && absDeltaX < ShooterConstants.FAR_X_THRESHOLD_INCHES - halfBand) {
                    farXBoostActive = false;
                }
            }
            boolean inFixedYZone = Double.isFinite(robotYInches)
                    && robotYInches >= ShooterConstants.FIXED_Y_MIN_INCHES
                    && robotYInches <= ShooterConstants.FIXED_Y_MAX_INCHES;
            if (inFixedYZone) {
                lastDistanceBaseRpm = ShooterConstants.FIXED_Y_ZONE_RPM;
                requestedRpm = ShooterConstants.FIXED_Y_ZONE_RPM;
            } else {
                if (Double.isFinite(hiveDistanceCm) && hiveDistanceCm >= 0) {
                    double curveRpm = rpmForDistance(hiveDistanceCm);
                    if (farXBoostActive) {
                        curveRpm += ShooterConstants.FAR_X_RPM_BOOST;
                    }
                    lastDistanceBaseRpm = curveRpm;
                }
                // A brief loss of distance must not bounce between the curve and the fixed target.
                double baseRpm = Double.isFinite(lastDistanceBaseRpm) ? lastDistanceBaseRpm : fixedRpm;
                requestedRpm = Range.clip(baseRpm + rpmTrim, ShooterConstants.MIN_RPM, ShooterConstants.MAX_RPM);
            }
            targetRpm = distanceTarget.update(requestedRpm, elapsed);
        } else {
            targetRpm = requestedRpm = fixedRpm;
        }

        double rawRpm = readRawRpm();
        lastRawRpm = rawRpm;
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
                readBatteryVoltage(), integralPower);
    }

    /** The lowest valid hub battery reading, NaN without one. Only the shot log reads it. */
    private double readBatteryVoltage() {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : voltageSensors) {
            double volts = sensor.getVoltage();
            if (volts > 0) lowest = Math.min(lowest, volts);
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
        fixedGains = true;
        gains.put(Gain.P, p);
        gains.put(Gain.I, i);
        gains.put(Gain.D, d);
        gains.put(Gain.F, f);
        resetFeedback();
    }

    /** The fitted target RPM, held at the curve endpoints outside the measured range. */
    private static double rpmForDistance(double distanceCm) {
        double clampedCm = Range.clip(distanceCm, ShooterConstants.DISTANCE_RPM_MIN_CM,
                ShooterConstants.DISTANCE_RPM_MAX_CM);
        double centeredCm = clampedCm - ShooterConstants.DISTANCE_RPM_CENTER_CM;
        return ShooterConstants.DISTANCE_RPM_OFFSET
                + ShooterConstants.DISTANCE_RPM_LINEAR_COEFFICIENT * centeredCm
                + ShooterConstants.DISTANCE_RPM_HYPOT_COEFFICIENT
                        * Math.hypot(centeredCm, ShooterConstants.DISTANCE_RPM_ROUNDING_CM);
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
        double step = selectedGain.step;
        long ticks = Math.round(gains.get(selectedGain) / step);
        ShooterDashboardConstants.set(selectedGain, Math.max(0, ticks + direction) * step);
        FtcDashboard.getInstance().updateConfig();        // show the new value on the web page
    }

    public void toggleFlywheel() {
        flywheelEnabled = !flywheelEnabled;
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

    public void toggleManualPower() {
        manual = !manual;
        resetFeedback();
    }

    public void adjustManualPower(int direction) {
        manualPower = Range.clip(manualPower + direction * ShooterConstants.MANUAL_POWER_STEP,
                0, ShooterConstants.MAX_POWER);
    }

    private void resetFeedback() {
        integralPower = 0;
        hasPreviousFeedbackSample = false;
    }

    public void stop() {
        setPower(0);
    }

    public void addTelemetry(Telemetry telemetry) {
        if (!fixedGains) {
            readDashboardGains();                         // also follows web edits during INIT
        }
        telemetry.addData("飞轮开关 (A/叉)", flywheelEnabled ? "开启" : "关闭");
        telemetry.addData("Shooter 目标 RPM", "%.0f", targetRpm);
        if (distanceRpmEnabled) {
            // The D-pad ← / → offset added to the fitted distance curve.
            telemetry.addData("Shooter RPM 微调", "%+.0f", rpmTrim);
            telemetry.addData("距离曲线原始 / 平滑目标 RPM", "%.0f / %.0f", requestedRpm, targetRpm);
        }
        telemetry.addData("Shooter 实际 RPM", "%.0f", filteredRpm);
        telemetry.addData("Shooter 功率", "%.3f", power);
        telemetry.addData("P / I / D / F", "%.6f / %.6f / %.6f / %.6f%s",
                gains.get(Gain.P), gains.get(Gain.I), gains.get(Gain.D), gains.get(Gain.F),
                gainsValid ? "" : "（Dashboard 参数无效，沿用上次）");
        telemetry.addData("Shooter 积分 / 可送球", "%+.3f / %s", integralPower, readyToFeed ? "是" : "等转速");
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
        String rpmMode = distanceRpmEnabled ? "按距离曲线" : "固定 RPM";
        telemetry.addData("飞轮模式", manual ? "手动功率" : "PIDF / " + rpmMode);
        telemetry.addData("手动设定功率", "%.3f", manualPower);
        telemetry.addData("当前选择", selectedGain.name());
    }

    private void setPower(double power) {
        this.power = power;
        encoderMotor.setPower(-power);
        followerMotor.setPower(power);
    }
}
