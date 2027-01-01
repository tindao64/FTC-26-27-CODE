package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.pedropathing.FollowerLinearOpMode;
import org.firstinspires.ftc.teamcode.teamspecific.Hardware;
import org.firstinspires.ftc.teamcode.teamspecific.HardwareManager;

@Autonomous(name = "AimingTestOpMode")
public class AimingTestOpMode extends LinearOpMode {
    HiveAiming aimer;
    String flywheelName = "FlywheelMot";
    DcMotor flyWheel;
    boolean useFlywheel = false;

    @Override
    public void runOpMode() throws InterruptedException {
        waitForStart();
        if (useFlywheel)
            flyWheel = hardwareMap.get(DcMotor.class, flywheelName);


        Hardware hardware = HardwareManager.INSTANCE.createHardware(hardwareMap);
        Follower follower = hardware.getFollower();
        follower.setStartingPose(new Pose(36, 60, Math.toRadians(90)));
        aimer = new HiveAiming(hardware, hardware.getVision(), follower);

        // flywheel always spin

        hardware.setFlywheel(1.0f);

        Pose shootPose = aimer.getShootingPose();
        Pose robotPose = follower.getPose();
        telemetry.addLine(String.valueOf(shootPose));
        telemetry.addLine(String.valueOf(robotPose));
        telemetry.addLine("Initialized");
        while(!shootPose.roughlyEquals(robotPose,0.5f)) //Less than half an inch away
        {
            telemetry.addLine("Target Pose: " + shootPose.getAsVector() + ", Robot Pose: " + robotPose.getAsVector());
            telemetry.update();
            //Go to shooting pose
            follower.followPath(new Path(new BezierLine(robotPose, shootPose)));
            //Wait until arrived
            while(follower.isBusy())
            {
                follower.update();
            }
            telemetry.addLine("Arrived!");
            telemetry.update();
            //Find our position again, and target pose
            shootPose = aimer.getShootingPose();
            robotPose = follower.getPose();
        }
        hardware.fire();

            sleep(1500);

        hardware.setFlywheel(0f);

        telemetry.addLine("Done!");
        telemetry.update();

    }

}
