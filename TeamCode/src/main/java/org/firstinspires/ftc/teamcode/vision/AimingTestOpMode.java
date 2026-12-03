package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.pedropathing.FollowerLinearOpMode;
import org.firstinspires.ftc.teamcode.teamspecific.Hardware;
import org.firstinspires.ftc.teamcode.teamspecific.HardwareManager;

@Autonomous(name = "AimingTestOpMode")
public class AimingTestOpMode extends FollowerLinearOpMode {
    HiveAiming aimer;
    String flywheelname = "FlywheelMot";
    DcMotor FlyWheel;

    @Override
    public void runOpMode() throws InterruptedException {
        FlyWheel = hardwareMap.get(DcMotor.class,flywheelname);
        initFollowerOpMode();

        follower.setStartingPose(new Pose(36, 60, Math.toRadians(90))); //Placeholder starting pose
        Hardware hardware = HardwareManager.INSTANCE.getHardware();
        aimer = new HiveAiming(hardware,hardware.createVision(hardwareMap),follower);

        Pose shootpose = aimer.getShootingPose();
        Pose robotPose = follower.getPose();

        telemetry.addLine("Initialized");
        telemetry.update();
        while(shootpose.distanceFrom(robotPose) < 0.5f) //Less than half an inch away
        {
            telemetry.addLine("Target Pose: " + shootpose.getAsVector() + ", Robot Pose: " + robotPose.getAsVector());
            telemetry.update();
            //Go to shooting pose
            PathChain chain = follower.pathBuilder()
                    .addPath(new BezierLine(robotPose,shootpose))
                    .build();
            follower.followPath(chain);
            waitForStart();
            //Wait until arrived
            while(follower.isBusy())
            {
                wait(50);
            }
            telemetry.addLine("Arrived!");
            telemetry.update();
            //Find our position again, and target pose
            shootpose = aimer.getShootingPose();
            robotPose = follower.getPose();
        }
        telemetry.addLine("Aimed Successfully!");
        telemetry.update();

        //Aimed successfully
        FlyWheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FlyWheel.setPower(1f); // FIRRRREEEEE MAX SPEED

        telemetry.addLine("Firing..");
        telemetry.update();

        wait(1500);

        FlyWheel.setPower(0f);

        telemetry.addLine("Done!");
        telemetry.update();
    }

}
