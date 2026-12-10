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
    String flywheelName = "FlywheelMot";
    DcMotor flyWheel;
    boolean useFlywheel = false;

    @Override
    public void runOpMode() throws InterruptedException {
        waitForStart();
        if (useFlywheel)
            flyWheel = hardwareMap.get(DcMotor.class, flywheelName);
        initFollowerOpMode();

        follower.setStartingPose(new Pose(36, 60, Math.toRadians(90))); //Placeholder starting pose
        Hardware hardware = HardwareManager.INSTANCE.getHardware();
        aimer = new HiveAiming(hardware,hardware.createVision(hardwareMap),follower);

        Pose shootPose = aimer.getShootingPose();
        Pose robotPose = follower.getPose();
        telemetry.addLine(String.valueOf(shootPose));
        telemetry.addLine(String.valueOf(robotPose));
        telemetry.addLine("Initialized");
        while(shootPose.distanceFrom(robotPose) > 0.1f) //Less than half an inch away
        {
            telemetry.addLine("Target Pose: " + shootPose.getAsVector() + ", Robot Pose: " + robotPose.getAsVector());
            telemetry.update();
            //Go to shooting pose
            PathChain chain = follower.pathBuilder()
                    .addPath(new BezierLine(robotPose,shootPose))
                    .build();
            follower.followPath(chain);
            //Wait until arrived
            while(follower.isBusy())
            {
                updateFollower();
                sleep(50);
            }
            telemetry.addLine("Arrived!");
            telemetry.update();
            //Find our position again, and target pose
            shootPose = aimer.getShootingPose();
            robotPose = follower.getPose();
        }
        telemetry.addLine("Aimed Successfully!");
        telemetry.update();
        if (useFlywheel) {
            //Aimed successfully
            flyWheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            flyWheel.setPower(1f); // FIRRRREEEEE MAX SPEED

            telemetry.addLine("Firing..");
            telemetry.update();

            sleep(1500);

            flyWheel.setPower(0f);
        }
        telemetry.addLine("Done!");
        telemetry.update();

    }

}
