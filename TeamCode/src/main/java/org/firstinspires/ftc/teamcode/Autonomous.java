package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.teamspecific.Hardware;
import org.firstinspires.ftc.teamcode.teamspecific.HardwareManager;
import org.firstinspires.ftc.teamcode.teamspecific.Team27964Hardware;
import org.firstinspires.ftc.teamcode.teamspecific.Team32514Hardware;
import org.firstinspires.ftc.teamcode.vision.HiveAiming;

@com.qualcomm.robotcore.eventloop.opmode.Autonomous
public class Autonomous extends LinearOpMode {
    HiveAiming aimer;
    Hardware hardware;
    Follower follower;
    final float aimingPositionPrecision = 1f; //Inches away from target aim to consider good enough to fire
    final float aimingAnglePrecision = 0.1f; //Radians away from target angle to consider good enough to fire
    @Override
    public void runOpMode() {

        //Initialize
        hardware = HardwareManager.INSTANCE.createHardware(hardwareMap);
        aimer = new HiveAiming(hardware);
        follower = hardware.getFollower();

        //Aim (We might not be perfectly aimed when we init)
        Pose currentPose = follower.pose();
        Pose targetPose = aimer.getShootingPose();
        while(currentPose.distance(targetPose) > aimingPositionPrecision || Math.abs(currentPose.heading() + (hardware instanceof Team32514Hardware ? ((Team32514Hardware) hardware).readTurretAngle() : 0f) - targetPose.heading()) > aimingAnglePrecision)
        {
            if(hardware instanceof Team32514Hardware) //Has turret
            {
                //Face & drive towards target position + Face turret towards hive
                Vector2D targetVector = targetPose.minus(currentPose).toVector2D();
                follower.setHeading(Math.atan2(targetVector.y(),targetVector.x()));
                ((Team32514Hardware)hardware).setTargetTurretHeading(targetPose.heading());
            }
            else if(hardware instanceof Team27964Hardware) //Doesn't have turret
            {
                //Face hive + drive towards target position
                follower.setHeading(targetPose.heading());
                follower.follow(new AtomicPath(new BezierCurve(currentPose,targetPose)));
            }
            while(follower.isBusy())
            {
                follower.update();
            }
        }

        //Fire
        hardware.fire();

    }

}
