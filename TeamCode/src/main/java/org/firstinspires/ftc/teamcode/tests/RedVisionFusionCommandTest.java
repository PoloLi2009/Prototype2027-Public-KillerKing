package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.vision.LimelightVision.Alliance;

@Disabled
@TeleOp(name = "Vision Fusion Command Test - Red", group = "Quest")
public final class RedVisionFusionCommandTest extends VisionFusionCommandTest {
    public RedVisionFusionCommandTest() {
        super(Alliance.RED);
    }
}
