package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;


@Autonomous(name = Red3TipsAuto.NAME, group = "Auto", preselectTeleOp = "Red")
public final class Red3TipsAuto extends ThreeTipsAuto {
    public static final String NAME = "Red3Tips3.0";
    public Red3TipsAuto() { super(false, NAME); }
}
