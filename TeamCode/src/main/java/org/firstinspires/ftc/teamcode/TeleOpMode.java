package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.teamspecific.Hardware;
import org.firstinspires.ftc.teamcode.teamspecific.HardwareManager;

@Configurable
@TeleOp(name="TeleOp OpMode")
public class TeleOpMode extends LinearOpMode {
    public static double FLYWHEEL_SPEED_CHANGE = 0.1;

    Hardware hardware;

    @Override
    public void runOpMode() {
        hardware = HardwareManager.INSTANCE.createHardware(hardwareMap);
        Follower follower = hardware.getFollower();

        waitForStart();


        double flywheelSpeed = 0.0;
        boolean isIntakeOn = false;

        while (opModeIsActive()) {
            follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);


            // flywheel speed dpad up/down
            if (gamepad1.dpadUpWasPressed()) {
                flywheelSpeed = Math.min(1.0, flywheelSpeed + FLYWHEEL_SPEED_CHANGE);
                hardware.setFlywheel(flywheelSpeed);
            }
            if (gamepad1.dpadDownWasPressed()) {
                flywheelSpeed = Math.max(0.0, flywheelSpeed - FLYWHEEL_SPEED_CHANGE);
                hardware.setFlywheel(flywheelSpeed);
            }


            // intake toggle with LT
            if (gamepad1.leftTriggerWasPressed()) {
                isIntakeOn = !isIntakeOn;
                hardware.setIntake(isIntakeOn ? 1.0 : 0.0);
            }

            // fire with RT
            if (gamepad1.rightTriggerWasPressed()) {
                hardware.fire();
            }

            hardware.teleOpControl(gamepad1);

            hardware.update();
        }
    }
}
