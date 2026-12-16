package org.firstinspires.ftc.teamcode.opmodes.teleops;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.vision.Alliance;

@TeleOp(name = "Blue Tuning", group = "Quest")
public final class KillerKingBlueTuningTeleOp extends KillerKingTeleOp {
    public KillerKingBlueTuningTeleOp() {
        super(Alliance.BLUE, true);
    }
}
