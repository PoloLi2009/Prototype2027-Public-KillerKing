package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Red alliance. Route: {@link Auto4Route}; behavior: {@link ThreeTipsAuto}. */
@Autonomous(name = Red4Auto.NAME, group = "Auto", preselectTeleOp = "Red")
public final class Red4Auto extends ThreeTipsAuto {
    public static final String NAME = "Auto4.0";
    public Red4Auto() { super(false, NAME, new Auto4Route(false)); }
}
