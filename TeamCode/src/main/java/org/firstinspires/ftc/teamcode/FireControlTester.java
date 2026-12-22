package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.teamspecific.Hardware;
import org.firstinspires.ftc.teamcode.teamspecific.HardwareManager;

public class FireControlTester extends OpMode {

    Hardware hardware;
    float flywheelSpeed = 0f;
    @Override
    public void init() {
        hardware = HardwareManager.INSTANCE.createHardware(hardwareMap);
    }

    @Override
    public void loop() {
        float increment = 0.2f;
        // map lb and rb to flywheel power control
        flywheelSpeed += gamepad1.right_bumper ? increment : 0f;
        flywheelSpeed -= gamepad1.left_bumper ? increment : 0f;
        hardware.setFlywheel(flywheelSpeed);
        if(gamepad1.rightTriggerWasPressed())
        {
            hardware.fire();
        }

        // map lt for intake
        hardware.setIntake(gamepad1.left_trigger_pressed ? 1f : 0f);
    }
}
