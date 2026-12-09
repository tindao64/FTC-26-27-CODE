package org.firstinspires.ftc.teamcode;

import com.pedropathing.ftc.localization.Encoder;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name="Encoder Testing")
public class OdometryTest extends OpMode {
    DcMotor encoder;
    @Override
    public void init() {
        encoder = hardwareMap.get(DcMotor.class,"Encoder");
    }

    @Override
    public void loop() {
        telemetry.addLine(String.valueOf(encoder.getCurrentPosition()));
        telemetry.update();
    }
}
