package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.teamspecific.Hardware;
import org.firstinspires.ftc.teamcode.teamspecific.HardwareManager;

public class FireControlTester extends OpMode {

    Hardware hardware;
    @Override
    public void init() {
        hardware = HardwareManager.INSTANCE.createHardware(hardwareMap);
    }

    @Override
    public void loop() {
        // map lb and rb to flywheel power control
        boolean increaseSpeed = gamepad1.right_bumper;
        boolean decreaseSpeed = gamepad1.left_bumper;

        // map rt for fire
        boolean fire = gamepad1.right_trigger_pressed;
        // map lt for intake
        boolean intake = gamepad1.left_trigger_pressed;

        hardware.controlFireSystem(increaseSpeed, decreaseSpeed, fire, intake);

    }
}
