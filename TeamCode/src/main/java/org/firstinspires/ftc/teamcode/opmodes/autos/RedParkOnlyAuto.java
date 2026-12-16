package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.vision.Alliance;

/** Red alliance parking route from the Pedro Visualizer export. */
@Autonomous(name = "RedParkOnly", group = "Auto", preselectTeleOp = "Red")
public final class RedParkOnlyAuto extends ParkOnlyAuto {
    private static final PoseFactory POSES = PoseFactory.degrees();

    public RedParkOnlyAuto() {
        super("RedParkOnly", Alliance.RED, POSES.of(9.7407, 134.4633, 90), POSES.of(9.8867, 114.8551, 0));
    }
}
