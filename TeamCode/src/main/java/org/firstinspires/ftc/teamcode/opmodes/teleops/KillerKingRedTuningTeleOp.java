package org.firstinspires.ftc.teamcode.opmodes.teleops;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.vision.LimelightVision.Alliance;

@TeleOp(name = "Red Tuning", group = "Quest")
public final class KillerKingRedTuningTeleOp extends KillerKingTeleOp {
    public KillerKingRedTuningTeleOp() {
        super(Alliance.RED, true);
    }
}
