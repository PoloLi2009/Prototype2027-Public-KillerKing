package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = Blue3TipsAuto.NAME, group = "Auto", preselectTeleOp = "Blue")
public final class Blue3TipsAuto extends ThreeTipsAuto {
    public static final String NAME = "Blue3Tips3.0";
    public Blue3TipsAuto() { super(true, NAME); }
}
