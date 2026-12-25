package org.firstinspires.ftc.teamcode.tests.sysid;

import java.util.ArrayList;
import java.util.List;

/** Forward rotation only. Voltage = kS + kV * RPM + kA * RPM/s. */
final class FlywheelModel {
    final double kS, kV, kA, rmsVolts, period, maxRpm, kP, maxP;

    private FlywheelModel(double s, double v, double a, double rms, double dt, double max, double filter) {
        kS = s;
        kV = v;
        kA = a;
        rmsVolts = rms;
        period = dt;
        maxRpm = max;
        // Exact discrete first-order plant with zero-order hold. Relative costs: 70 RPM vs 1.5 V.
        double A = Math.exp(-v * dt / a);
        double B = (1 - A) / v;
        double q = 1.0 / (70 * 70), r = 1.0 / (1.5 * 1.5);
        double p = q;
        for (int n = 0; n < 500; n++) {
            double next = q + A * A * p * r / (r + B * B * p);
            if (Math.abs(next - p) < 1e-12) break;
            p = next;
        }
        double lqr = A * B * p / (r + B * B * p);
        // Conservative bandwidth cap for the RPM filter and measured loop period.
        maxP = a / (2 * (filter + dt)) - v;
        kP = Math.min(lqr, maxP);
        if (!Double.isFinite(kP) || kP <= 0) throw new IllegalArgumentException("采样或滤波延迟过大");
    }

    double volts(double target, double rpm, double gain) {
        return target <= 0 ? 0 : kS + kV * target + gain * (target - rpm);
    }

    static final class Capture {
        private final List<double[]> rows = new ArrayList<>();
        private double duration, areaRpm, areaV, firstRpm, lastRpm, maxRpm, totalTime;
        private int intervals, rampWindows, stepWindows;
        private boolean primed;

        void newSegment() {
            primed = false;
            duration = areaRpm = areaV = 0;
        }

        // Voltage belongs to the interval that just ended. Never fit unpowered coasting.
        void add(boolean step, double dt, double rpm, double voltage) {
            if (!Double.isFinite(dt) || dt <= 0 || dt > .10 || !Double.isFinite(rpm)
                    || !Double.isFinite(voltage) || voltage <= 0 || rpm < 400) {
                newSegment();
                return;
            }
            maxRpm = Math.max(maxRpm, rpm);
            if (!primed) {
                firstRpm = lastRpm = rpm;
                primed = true;
                return;
            }
            totalTime += dt;
            intervals++;
            duration += dt;
            areaRpm += .5 * (rpm + lastRpm) * dt;
            areaV += voltage * dt;
            lastRpm = rpm;
            if (duration < .18) return;
            // Integrating the model avoids differencing two noisy adjacent readings.
            rows.add(new double[]{areaRpm / duration, (rpm - firstRpm) / duration, areaV / duration});
            if (step) stepWindows++; else rampWindows++;
            firstRpm = rpm;
            duration = areaRpm = areaV = 0;
        }

        int size() { return rows.size(); }

        FlywheelModel fit(double filter, double target) {
            if (rampWindows < 10 || stepWindows < 6) throw new IllegalArgumentException("有效升压或阶跃数据不足");
            if (target > maxRpm) throw new IllegalArgumentException("实测转速未覆盖目标，请降低目标或检查供电");
            double x = 0, y = 0, z = 0;
            for (double[] row : rows) {
                x += row[0]; y += row[1]; z += row[2];
            }
            int n = rows.size();
            x /= n; y /= n; z /= n;
            // Centered two-variable least squares with a free intercept.
            double xx = 0, yy = 0, xy = 0, xz = 0, yz = 0;
            for (double[] row : rows) {
                double dx = row[0] - x, dy = row[1] - y, dz = row[2] - z;
                xx += dx * dx; yy += dy * dy; xy += dx * dy; xz += dx * dz; yz += dy * dz;
            }
            double det = xx * yy - xy * xy;
            if (det <= .01 * xx * yy) throw new IllegalArgumentException("缺少有效的动态响应");
            double v = (xz * yy - yz * xy) / det;
            double a = (yz * xx - xz * xy) / det;
            double s = z - v * x - a * y;
            double error = 0;
            for (double[] row : rows) {
                double residual = row[2] - s - v * row[0] - a * row[1];
                error += residual * residual;
            }
            double rms = Math.sqrt(error / n);
            if (!Double.isFinite(rms) || rms > .50 || s < 0 || v <= 0 || a <= 0 || s + v * target > 10)
                throw new IllegalArgumentException("拟合不可靠，请检查电压、编码器和机械阻力后重测");
            return new FlywheelModel(s, v, a, rms, totalTime / intervals, maxRpm, filter);
        }
    }
}
