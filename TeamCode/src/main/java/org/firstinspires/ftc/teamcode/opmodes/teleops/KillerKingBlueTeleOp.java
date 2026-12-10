package org.firstinspires.ftc.teamcode.opmodes.teleops;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.vision.LimelightVision.Alliance;

@TeleOp(name = "Blue", group = "Main")
public final class KillerKingBlueTeleOp extends KillerKingTeleOp {
    public KillerKingBlueTeleOp() {
        super(Alliance.BLUE, false);
    }
}
