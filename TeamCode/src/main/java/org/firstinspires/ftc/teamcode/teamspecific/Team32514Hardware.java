package org.firstinspires.ftc.teamcode.teamspecific;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.vision.Vision;

public class Team32514Hardware extends Hardware{

    static {
        HardwareManager.INSTANCE.registerHardware("Team 32514 Bot", Team32514Hardware::new);
    }

    @Override
    public Follower createFollower(HardwareMap hardwareMap) {
        return null;
    }

    @Override
    public Vision createVision(HardwareMap hardwareMap) {
        return null;
    }

    @Override
    public Pose3D getCameraMountingPose() {
        return null;
    }
}
