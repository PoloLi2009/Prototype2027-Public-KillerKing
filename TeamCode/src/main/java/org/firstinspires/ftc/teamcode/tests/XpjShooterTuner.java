package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterDashboardConstants;

import java.util.Arrays;

/** Empty-flywheel PIDF sweep adapted from 2027 Public to KillerKing hardware and control. */
@Config
@TeleOp(name = "xpj shooter tuner", group = "Quest")
public final class XpjShooterTuner extends LinearOpMode {
    // Minimum and maximum target RPM in KillerKing's raw eight-point shooting table.
    public static double lowTestRpm = 3300.0;
    public static double highTestRpm = 4000.0;

    private static final long SAMPLE_MS = 20;
    private static final double STABLE_SECONDS = 0.05;
    private static final double FIXED_POWER_WARMUP_SECONDS = 1.10;
    private static final double FIXED_POWER_TIMEOUT_SECONDS = 4.0;
    private static final double STEADY_WINDOW_SECONDS = 0.40;
    private static final double STEP_SECONDS = 3.0;
    private static final double[] POWER_FRACTIONS = {0.25, 0.40, 0.55, 0.70, 0.85, 1.0};
    private static final int[] P_FACTORS = {1, 2, 3, 4, 5};
    // KillerKing integrates RPM error in seconds without FTCLib's integral clamp.
    private static final double[] I_FACTORS = {0.0, 0.25, 0.5, 1.0, 2.0, 4.0};

    private Shooter shooter;
    private double powerLimit;
    private double speedLimit;
    private double enterTolerance;
    private double exitTolerance;

    @Override
    public void runOpMode() throws InterruptedException {
        shooter = new Shooter(hardwareMap);
        try {
            shooter.stop();
            telemetry.addLine("Set test targets in the XpjShooterTuner Dashboard config.");
            telemetry.addLine("Motors 00 / 01; feedback from 00 only; targets are RPM.");
            telemetry.addLine("Empty the shooter. After START, hold R2 to tune.");
            telemetry.addLine("Release R2 or press B to stop.");
            telemetry.update();
            waitForStart();
            while (opModeIsActive() && !gamepad1.b && triggerHeld()) {
                sleep(SAMPLE_MS);
            }
            while (opModeIsActive() && !gamepad1.b && !triggerHeld()) {
                sleep(SAMPLE_MS);
            }
            tune();
        } catch (TuningStopped stopped) {
            telemetry.addData("Tuning stopped", stopped.getMessage());
        } finally {
            try {
                shooter.stop();
            } finally {
                CommandScheduler.getInstance().unregisterSubsystem(shooter);
            }
        }
        telemetry.setMsTransmissionInterval(0);
        telemetry.update();
        while (opModeIsActive()) {
            sleep(100);
        }
    }

    private void tune() {
        double low = lowTestRpm;
        double high = highTestRpm;
        powerLimit = ShooterConstants.MAX_POWER;
        enterTolerance = ShooterConstants.FEED_START_RPM;
        exitTolerance = enterTolerance * 1.25;
        double baselineP = ShooterDashboardConstants.P;
        double baselineI = ShooterDashboardConstants.I;
        requireActive();
        if (!Double.isFinite(low) || !Double.isFinite(high) || low <= ShooterConstants.MIN_RPM || high <= low || high > ShooterConstants.MAX_RPM
                || !Double.isFinite(powerLimit) || powerLimit <= 0.0 || powerLimit > 1.0
                || !Double.isFinite(enterTolerance) || enterTolerance <= 0.0
                || !Double.isFinite(exitTolerance) || exitTolerance < enterTolerance) {
            throw new TuningStopped("Check the test targets, power limit and readiness settings.");
        }
        telemetry.addData("Test targets", "%.0f and %.0f RPM", low, high);
        speedLimit = Math.min(ShooterConstants.MAX_RPM, high * 1.25);
        double kF = measureFeedforward(low, high);
        double[] candidates = new double[P_FACTORS.length + 1];
        for (int i = 0; i < P_FACTORS.length; i++) {
            candidates[i] = P_FACTORS[i] * kF;
        }
        candidates[P_FACTORS.length] = baselineP;
        Arrays.sort(candidates);
        double bestP = Double.NaN;
        double bestTime = Double.POSITIVE_INFINITY;
        for (double kP : candidates) {
            if (!Double.isFinite(kP) || kP <= 0.0) continue;
            double worstTime = testCycle(kP, 0.0, kF, low, high);
            if (worstTime < bestTime - SAMPLE_MS / 1000.0) {
                bestP = kP;
                bestTime = worstTime;
            }
        }
        requireActive();
        telemetry.addData("Tested targets", "%.0f and %.0f RPM", low, high);
        telemetry.addData("Measured kF", "%.8f", kF);
        if (!Double.isFinite(bestP)) {
            throw new TuningStopped("No P candidate settled at both speeds.");
        }

        double[] integralCandidates = new double[I_FACTORS.length + 1];
        for (int i = 0; i < I_FACTORS.length; i++) {
            integralCandidates[i] = I_FACTORS[i] * kF;
        }
        integralCandidates[I_FACTORS.length] = baselineI;
        Arrays.sort(integralCandidates);
        double bestI = Double.NaN;
        bestTime = Double.POSITIVE_INFINITY;
        for (double kI : integralCandidates) {
            if (!Double.isFinite(kI) || kI < 0.0) continue;
            double worstTime = testCycle(bestP, kI, kF, low, high);
            if (worstTime < bestTime - SAMPLE_MS / 1000.0) {
                bestI = kI;
                bestTime = worstTime;
            }
        }
        requireActive();
        if (!Double.isFinite(bestI)) {
            throw new TuningStopped("No I candidate settled at both speeds.");
        }

        telemetry.addLine("Bench recommendation only. Copy P / I / D / F into ShooterDashboardConstants to apply.");
        telemetry.addData("Tested targets", "%.0f and %.0f RPM", low, high);
        telemetry.addData("Worst step settling time", "%.0f ms", bestTime * 1000.0);
        telemetry.addData("kP", "%.8f", bestP);
        telemetry.addData("kI", "%.8f", bestI);
        telemetry.addData("kD", "0.0");
        telemetry.addData("kF", "%.8f", kF);
    }

    private double measureFeedforward(double low, double high) {
        double[] powers = new double[POWER_FRACTIONS.length];
        double[] speeds = new double[POWER_FRACTIONS.length];
        int count = 0;
        for (double fraction : POWER_FRACTIONS) {
            double power = fraction * powerLimit;
            double speed = measureFixedPower(power);
            if (count > 0 && speed <= speeds[count - 1]) {
                throw new TuningStopped("Speed did not increase with fixed power.");
            }
            powers[count] = power;
            speeds[count] = speed;
            count++;
            if (speed >= high) {
                break;
            }
        }
        double lowPower = powerAtVelocity(low, powers, speeds, count);
        double highPower = powerAtVelocity(high, powers, speeds, count);
        if (!Double.isFinite(lowPower) || !Double.isFinite(highPower)) {
            throw new TuningStopped("Fixed-power readings did not bracket both target speeds.");
        }
        double kF = (low * lowPower + high * highPower) / (low * low + high * high);
        if (highPower >= powerLimit || kF * high >= powerLimit) {
            throw new TuningStopped("The high target leaves no power for speed recovery.");
        }
        return kF;
    }

    private double measureFixedPower(double power) {
        telemetry.addData("Stage", "Fixed power %.2f", power);
        telemetry.update();
        applyPower(power);
        ElapsedTime timer = new ElapsedTime();
        while (timer.seconds() < FIXED_POWER_WARMUP_SECONDS) {
            requireActive();
            readVelocity();
            sleep(SAMPLE_MS);
        }

        double average;
        double min;
        double max;
        int samples;
        do {
            double windowEnd = Math.min(timer.seconds() + STEADY_WINDOW_SECONDS, FIXED_POWER_TIMEOUT_SECONDS);
            double sum = 0.0;
            min = Double.POSITIVE_INFINITY;
            max = Double.NEGATIVE_INFINITY;
            samples = 0;
            while (timer.seconds() < windowEnd) {
                requireActive();
                double speed = readVelocity();
                sum += speed;
                min = Math.min(min, speed);
                max = Math.max(max, speed);
                samples++;
                sleep(SAMPLE_MS);
            }
            requireActive();
            average = samples == 0 ? Double.NaN : sum / samples;
            if (samples >= 6) {
                if (average <= 0.0) break;
                if (max - min <= Math.max(30.0, average * 0.06)) return average;
            }
        } while (timer.seconds() + STEADY_WINDOW_SECONDS <= FIXED_POWER_TIMEOUT_SECONDS);

        telemetry.addData("Fixed-power window", "power %.2f / avg %.0f / min %.0f / max %.0f RPM / %d samples",
                power, average, min, max, samples);
        if (samples < 6) {
            throw new TuningStopped("Too few encoder samples in the fixed-power window.");
        }
        if (average <= 0.0) {
            throw new TuningStopped("00 encoder reported zero throughout the fixed-power window.");
        }
        throw new TuningStopped("00 encoder speed did not settle at fixed power.");
    }

    private double testCycle(double kP, double kI, double kF, double low, double high) {
        if (!Double.isFinite(testStep(kP, kI, kF, low))) {
            return Double.POSITIVE_INFINITY;
        }
        double upTime = testStep(kP, kI, kF, high);
        if (!Double.isFinite(upTime)) return Double.POSITIVE_INFINITY;
        double downTime = testStep(kP, kI, kF, low);
        return Math.max(upTime, downTime);
    }

    private double testStep(double kP, double kI, double kF, double target) {
        telemetry.addData("Stage", "Testing P %.6f / I %.6f at %.0f RPM",
                kP, kI, target);
        telemetry.update();
        shooter.setGains(kP, kI, 0.0, kF);
        shooter.setTargetRpm(target);
        shooter.startControl(getRuntime());
        ElapsedTime timer = new ElapsedTime();
        double inBandSince = Double.NaN;
        double readyAt = Double.NaN;
        double lastSample = 0.0;
        double tailMin = Double.POSITIVE_INFINITY;
        double tailMax = Double.NEGATIVE_INFINITY;
        double output = 0.0;
        while (timer.seconds() < STEP_SECONDS) {
            requireActive();
            readVelocity(); // Reject invalid raw 00 feedback before calculating motor power.
            shooter.updateControl(getRuntime(), Double.NaN);
            double speed = shooter.getFilteredRpm();
            double elapsed = timer.seconds();
            if (speed == 0.0 && elapsed >= STEADY_WINDOW_SECONDS) {
                throw new TuningStopped("No 00 encoder speed during closed-loop testing.");
            }
            double tolerance = Double.isFinite(readyAt) ? exitTolerance : enterTolerance;
            if (Math.abs(speed - target) > tolerance || elapsed - lastSample > 0.10) {
                inBandSince = Double.NaN;
                readyAt = Double.NaN;
            } else if (!Double.isFinite(inBandSince)) {
                inBandSince = elapsed;
            } else if (!Double.isFinite(readyAt) && elapsed - inBandSince >= STABLE_SECONDS) {
                readyAt = elapsed;
            }
            lastSample = elapsed;
            if (elapsed >= STEP_SECONDS - STEADY_WINDOW_SECONDS) {
                tailMin = Math.min(tailMin, speed);
                tailMax = Math.max(tailMax, speed);
            }
            output = shooter.getPower();
            sleep(SAMPLE_MS);
        }
        requireActive();
        telemetry.addData("Last closed-loop step", "P %.6f / I %.6f / target %.0f / 00 %.0f to %.0f RPM / power %.2f",
                kP, kI, target, tailMin, tailMax, output);
        return Double.isFinite(readyAt) && timer.seconds() - lastSample <= 0.10
                ? readyAt : Double.POSITIVE_INFINITY;
    }

    static double powerAtVelocity(double target, double[] powers, double[] speeds, int count) {
        if (count < 2 || target < speeds[0] || target > speeds[count - 1]) {
            return Double.NaN;
        }
        for (int i = 1; i < count; i++) {
            if (target <= speeds[i]) {
                double fraction = (target - speeds[i - 1]) / (speeds[i] - speeds[i - 1]);
                return powers[i - 1] + fraction * (powers[i] - powers[i - 1]);
            }
        }
        return Double.NaN;
    }

    private boolean triggerHeld() {
        return gamepad1.right_trigger > 0.5;
    }

    private void requireActive() {
        if (!opModeIsActive() || Thread.currentThread().isInterrupted()
                || gamepad1.b || !triggerHeld()) {
            throw new TuningStopped("Operator canceled the run.");
        }
        if (Double.compare(powerLimit, ShooterConstants.MAX_POWER) != 0) {
            throw new TuningStopped("Power limit changed during tuning.");
        }
    }

    private void applyPower(double power) {
        requireActive();
        if (!Double.isFinite(power) || power < 0.0 || power > powerLimit) {
            throw new TuningStopped("Invalid trial power.");
        }
        // Shooter owns the 00 negative / 01 positive output mapping and motor setup.
        shooter.setOpenLoopPower(power);
    }

    private double readVelocity() {
        double speed = shooter.readRawRpm();
        if (!Double.isFinite(speed) || speed < 0.0 || speed > speedLimit) {
            throw new TuningStopped("00 encoder speed is invalid or negative or above the test limit.");
        }
        return speed;
    }

    private static final class TuningStopped extends RuntimeException {
        TuningStopped(String message) {
            super(message);
        }
    }
}
