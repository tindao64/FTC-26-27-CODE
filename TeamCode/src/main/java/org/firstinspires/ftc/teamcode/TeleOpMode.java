package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.teamspecific.Hardware;
import org.firstinspires.ftc.teamcode.teamspecific.HardwareManager;

@TeleOp(name="TeleOp OpMode")
public class TeleOpMode extends LinearOpMode {

    Hardware hardware;

    @Override
    public void runOpMode() {
        hardware = HardwareManager.INSTANCE.createHardware(hardwareMap);
        Follower follower = hardware.getFollower();

        waitForStart();

        while (opModeIsActive()) {
            follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
            if(gamepad1.dpad_left)
            {
                telemetry.addLine("Dpad Left");
                telemetry.update();
            }
            else if(gamepad1.dpad_right)
            {
                telemetry.addLine("Dpad Right");
                telemetry.update();
            }
            hardware.teleOpControl(gamepad1);

            hardware.update();
        }
    }
}
