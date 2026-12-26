package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "S2 Servo Trim", group = "Quest")
public final class S2ServoTrim extends LinearOpMode {
    @Override
    public void runOpMode() {
        // 只控制 s2，不初始化双舵机云台。用千分位整数避免反复加减产生误差。
        Servo servo = hardwareMap.get(Servo.class, "s2");
        int position = 500;
        boolean enabled = false;

        telemetry.addLine("只调 s2，先确认 s01 不会与它对抗");
        telemetry.addLine("START 后按主操 A 到 0.500，再用方向键调节");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            int step = 0;
            if (gamepad1.dpadLeftWasPressed())  step -= 1;
            if (gamepad1.dpadRightWasPressed()) step += 1;
            if (gamepad1.dpadDownWasPressed())  step -= 10;
            if (gamepad1.dpadUpWasPressed())    step += 10;

            // 按 A 才首次上力，之后每按一次方向键走一步。
            if (gamepad1.aWasPressed()) {
                enabled = true;
                position = 500;
                servo.setPosition(position / 1000.0);
            } else if (enabled && step != 0) {
                position = Math.max(0, Math.min(1000, position + step));
                servo.setPosition(position / 1000.0);
            }

            if (enabled) {
                telemetry.addData("s2 指令位置", "%.3f", position / 1000.0);
            } else {
                telemetry.addLine("尚未发送位置，主操按 A 到 0.500");
            }
            telemetry.addLine("主操  ←/→ 微调 ±0.001   ↓/↑ 粗调 ±0.010   A 回中");
            telemetry.update();
            sleep(10);
        }
    }
}
