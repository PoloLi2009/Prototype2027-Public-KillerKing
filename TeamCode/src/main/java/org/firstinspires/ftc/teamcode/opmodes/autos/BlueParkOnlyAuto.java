package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.vision.Alliance;

/** Blue alliance parking route, rotated 180 degrees from {@link RedParkOnlyAuto}. */
@Autonomous(name = "BlueParkOnly", group = "Auto", preselectTeleOp = "Blue")
public final class BlueParkOnlyAuto extends ParkOnlyAuto {
    private static final PoseFactory POSES = PoseFactory.degrees();

    public BlueParkOnlyAuto() {
        super("BlueParkOnly", Alliance.BLUE, POSES.of(131.7593, 7.0367, 270), POSES.of(131.6133, 26.6449, 180));
    }
}
