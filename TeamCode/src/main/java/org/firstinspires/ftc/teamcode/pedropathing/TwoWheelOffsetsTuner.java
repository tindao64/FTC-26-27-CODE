package org.firstinspires.ftc.teamcode.pedropathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.localizers.Encoder;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.teamspecific.Hardware;
import org.firstinspires.ftc.teamcode.teamspecific.HardwareManager;

@TeleOp(group = "Tuning")
public class TwoWheelOffsetsTuner extends LinearOpMode {

    double INCHES_PER_TICK = 0.00112711963;

    @Override
    public void runOpMode() throws InterruptedException {
        Hardware hardware = HardwareManager.INSTANCE.createHardware(hardwareMap);
        Follower follower = hardware.getFollower();

        IMU imu = hardwareMap.get(IMU.class, "imu");

        DcMotorEx[] pods = new DcMotorEx[2];

        pods[0] = hardwareMap.get(DcMotorEx.class, "motorFL");
        pods[1] = hardwareMap.get(DcMotorEx.class, "motorBL");

        int[] startTicks = new int[2];
        for (int i = 0; i < pods.length; i++) {
            startTicks[i] = pods[i].getCurrentPosition();
        }


        waitForStart();

        double prevHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double totalHeading = 0;

        while (opModeIsActive()) {
            follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x * 0.5);
            hardware.update();

            double currentHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double delta = Math.atan2(
                    Math.sin(currentHeading - prevHeading),
                    Math.cos(currentHeading - prevHeading)
            );
            totalHeading += delta;
            prevHeading = currentHeading;


            telemetry.addLine("total heading " + totalHeading);

            for (int i = 0; i < pods.length; ++i) {
                DcMotorEx pod = pods[i];


                double totalTicks = pod.getCurrentPosition() - startTicks[i];

                double position = totalTicks * INCHES_PER_TICK;

                double radius = position / totalHeading;
                telemetry.addLine("Encoder offset " + radius + " at pos " + position);
            }

            telemetry.update();
        }
    }
}
