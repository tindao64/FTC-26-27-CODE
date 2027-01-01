package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.teamspecific.Hardware;
import org.firstinspires.ftc.teamcode.teamspecific.HardwareManager;
import org.firstinspires.ftc.teamcode.vision.HiveAiming;

@com.qualcomm.robotcore.eventloop.opmode.Autonomous
public class Autonomous extends OpMode {
    HiveAiming aimer;
    Hardware hardware;
    Follower follower;
    @Override
    public void init() {
        hardware = HardwareManager.INSTANCE.createHardware(hardwareMap);
        aimer = new HiveAiming(hardware);
        follower = hardware.getFollower();
    }

    @Override
    public void loop() {

    }
}
