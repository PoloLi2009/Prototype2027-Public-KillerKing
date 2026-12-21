package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;

import java.util.HashMap;
import java.util.Map;
import java.util.TreeMap;

/**
 * 读取云台舵机 Analog 反馈电压的测试程序。
 * 默认不给云台舵机上力，便于直接手转云台观察读数；按手柄 1 的 A 可切换为手柄控制舵机转动。
 */
@TeleOp(name = "Turret Analog Test", group = "Test")
public final class TurretAnalogTest extends LinearOpMode {
    private static final double FINE_STEP = 0.01;
    private static final double COARSE_STEP = 0.05;
    private static final double STICK_DEADZONE = 0.08;
    private static final double STICK_SPEED_POS_PER_SEC = 0.35;

    @Override
    public void runOpMode() {
        telemetry.setMsTransmissionInterval(50);

        Map<String, AnalogInput> analogs = new TreeMap<>();
        for (Map.Entry<String, AnalogInput> entry : hardwareMap.analogInput.entrySet()) {
            analogs.put(entry.getKey(), entry.getValue());
        }

        Servo firstServo = hardwareMap.tryGet(Servo.class, TurretConstants.FIRST_SERVO_NAME);
        Servo secondServo = hardwareMap.tryGet(Servo.class, TurretConstants.SECOND_SERVO_NAME);

        Map<String, Double> minVoltages = new HashMap<>();
        Map<String, Double> maxVoltages = new HashMap<>();

        boolean servoEnabled = false;
        double servoPosition = TurretConstants.CENTER_POSITION;
        boolean lastA = false;
        boolean lastB = false;
        boolean lastX = false;
        boolean lastUp = false;
        boolean lastDown = false;
        boolean lastLeft = false;
        boolean lastRight = false;

        while (opModeInInit()) {
            updateTelemetry(analogs, minVoltages, maxVoltages, servoEnabled, servoPosition,
                    firstServo != null || secondServo != null, true);
            sleep(20);
        }

        if (isStopRequested()) {
            return;
        }

        ElapsedTime loopTimer = new ElapsedTime();
        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();

            boolean a = gamepad1.a;
            boolean b = gamepad1.b;
            boolean x = gamepad1.x;
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;

            if (x && !lastX) {
                minVoltages.clear();
                maxVoltages.clear();
            }

            if (a && !lastA && (firstServo != null || secondServo != null)) {
                servoEnabled = true;
                applyServoPosition(firstServo, secondServo, servoPosition);
            }

            if (servoEnabled) {
                boolean changed = false;
                if (b && !lastB) {
                    servoPosition = TurretConstants.CENTER_POSITION;
                    changed = true;
                }
                if (up && !lastUp) {
                    servoPosition += COARSE_STEP;
                    changed = true;
                }
                if (down && !lastDown) {
                    servoPosition -= COARSE_STEP;
                    changed = true;
                }
                if (right && !lastRight) {
                    servoPosition += FINE_STEP;
                    changed = true;
                }
                if (left && !lastLeft) {
                    servoPosition -= FINE_STEP;
                    changed = true;
                }
                double stick = gamepad1.left_stick_x;
                if (Math.abs(stick) > STICK_DEADZONE) {
                    servoPosition += stick * STICK_SPEED_POS_PER_SEC * dt;
                    changed = true;
                }
                if (changed) {
                    servoPosition = Range.clip(servoPosition, 0.0, 1.0);
                    applyServoPosition(firstServo, secondServo, servoPosition);
                }
            }

            lastA = a;
            lastB = b;
            lastX = x;
            lastUp = up;
            lastDown = down;
            lastLeft = left;
            lastRight = right;

            updateTelemetry(analogs, minVoltages, maxVoltages, servoEnabled, servoPosition,
                    firstServo != null || secondServo != null, false);
        }
    }

    private static void applyServoPosition(Servo firstServo, Servo secondServo, double position) {
        if (firstServo != null) {
            firstServo.setPosition(position);
        }
        if (secondServo != null) {
            secondServo.setPosition(position);
        }
    }

    private void updateTelemetry(Map<String, AnalogInput> analogs,
                                 Map<String, Double> minVoltages,
                                 Map<String, Double> maxVoltages,
                                 boolean servoEnabled,
                                 double servoPosition,
                                 boolean hasServos,
                                 boolean inInit) {
        if (inInit) {
            telemetry.addLine("INIT 中已实时读取 Analog，可直接手转云台（START 后可用手柄控制）");
        } else {
            telemetry.addLine("手转云台可直接看读数；按 X 清空最小/最大值");
            if (hasServos) {
                telemetry.addLine("按 A 启用舵机控制：左摇杆 X 连续转，←/→ ±0.01，↑/↓ ±0.05，B 回中 0.50");
            }
        }

        if (!hasServos) {
            telemetry.addData("云台舵机", "未配置 (%s / %s)",
                    TurretConstants.FIRST_SERVO_NAME, TurretConstants.SECOND_SERVO_NAME);
        } else if (!servoEnabled) {
            telemetry.addData("云台舵机", "未上力（可直接手转；按 A 启用手柄控制）");
        } else {
            double offsetDeg = (servoPosition - TurretConstants.CENTER_POSITION)
                    * TurretConstants.SERVO_TRAVEL_DEGREES / TurretConstants.SERVO_DIRECTION;
            telemetry.addData("云台舵机指令位置", "%.3f (相对中位 %+.1f°)", servoPosition, offsetDeg);
        }

        if (analogs.isEmpty()) {
            telemetry.addLine("未找到任何 AnalogInput 设备！请在 Robot Configuration 的 Analog Input 端口添加设备。");
        } else {
            for (Map.Entry<String, AnalogInput> entry : analogs.entrySet()) {
                String name = entry.getKey();
                AnalogInput input = entry.getValue();
                double voltage = input.getVoltage();
                double maxV = input.getMaxVoltage();
                double ratio = maxV > 0.0 ? voltage / maxV : Double.NaN;

                double minSeen = minVoltages.containsKey(name) ? Math.min(minVoltages.get(name), voltage) : voltage;
                double maxSeen = maxVoltages.containsKey(name) ? Math.max(maxVoltages.get(name), voltage) : voltage;
                minVoltages.put(name, minSeen);
                maxVoltages.put(name, maxSeen);

                telemetry.addData("Analog [" + name + "]", "%.4f V  (%.1f%%, 满量程 %.2f V)",
                        voltage, ratio * 100.0, maxV);
                telemetry.addData("范围 [" + name + "]", "min %.4f V / max %.4f V", minSeen, maxSeen);
            }
        }
        telemetry.update();
    }
}
