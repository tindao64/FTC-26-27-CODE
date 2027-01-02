package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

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
    final float fireTime = 1.5f;
    @Override
    public void runOpMode() { //General flow is aim&shoot -> get balls from garden -> aim&shoot -> park

        //Initialize
        hardware = HardwareManager.INSTANCE.createHardware(hardwareMap);
        aimer = new HiveAiming(hardware);
        follower = hardware.getFollower();

        aim(1f); //Because we might not be perfectly aimed when we init
        fire();


        //Go to garden and get balls
        //Comments explaining assume red alliance
        follower.setHeading((GameState.INSTANCE.teamColor == GameState.TeamColor.RED ? 270f : 90f) * (Math.PI / 180f)); //Towards hive in bottom left (assuming clockwise & 0 is north & is radians)
        //Field is 12 * 12 ft -> 144 * 144" -> bottom left is -72,-72, garden contains 4 pollen, pollen has 2.8" diameter, 4*2.8=11.2"
        //Move just to the right of the bottom left garden
        float robotX = /*TODO replace with positive x offset from bottom left corner of robot to center(assuming robot is facing left)*/0f; //Might want to have these in hardware
        float robotY = /*TODO replace with 1/2 the width of the robot*/0f;

        Vector2D beforeRedGarden = Vector2D.cartesian(-72f/*1/2 the field*/ + 11.2f/*balls*/ + 1f/*just buffer*/ + robotX,-72/*1/2 the field*/ + robotY);
        Vector2D beforeBlueGarden = Vector2D.cartesian(72f/*1/2 the field*/ - 11.2f/*balls*/ - 1f/*just buffer*/ - robotX,-72/*1/2 the field*/ + robotY);
        goTo(GameState.INSTANCE.teamColor == GameState.TeamColor.RED ? beforeRedGarden : beforeBlueGarden);

        hardware.setIntake(1f);

        Vector2D redGarden = Vector2D.cartesian(-72f/*1/2 the field*/ + robotX,-72/*1/2 the field*/ + robotY);
        Vector2D blueGarden = Vector2D.cartesian(72f/*1/2 the field*/ - robotX,-72/*1/2 the field*/ + robotY);
        goTo(GameState.INSTANCE.teamColor == GameState.TeamColor.RED ? redGarden : blueGarden);

        hardware.setIntake(0f);

        aim(Float.MAX_VALUE);
        fire();

        //Park
        Vector2D redParking = Vector2D.cartesian(-72f + robotX,36f);
        Vector2D blueParking = Vector2D.cartesian(72f - robotX,-36f);
        follower.setHeading(0f); //(assuming clockwise & 0 is north)
        goTo(GameState.INSTANCE.teamColor == GameState.TeamColor.RED ? redParking : blueParking);
    }
    private void goTo(Vector2D vec)
    {
        //I'm assuming this doesn't override the heading
        follower.follow(new AtomicPath(new BezierCurve(vec))); //There is probably a better way to do a straight line, but IDK what it is
        while(follower.isBusy())
        {
            follower.update();
        }
    }
    private void fire()
    {
        ElapsedTime timer = new ElapsedTime();
        hardware.fire();
        //Wait, but still update follower(in case we get bumped into or smth)
        while(timer.seconds() < fireTime)
        {
            follower.update();
        }
    }
    private void aim(float timeLimitSeconds)
    {
        //end if close enough or been >timeLimit
        ElapsedTime timer = new ElapsedTime();
        Pose currentPose = follower.pose();
        Pose targetPose = aimer.getShootingPose();
        while ((currentPose.distance(targetPose) > aimingPositionPrecision || Math.abs(currentPose.heading() + (hardware instanceof Team32514Hardware ? ((Team32514Hardware) hardware).readTurretAngle() : 0f) - targetPose.heading()) > aimingAnglePrecision) && timer.seconds() < timeLimitSeconds)
        {
            if(hardware instanceof Team32514Hardware) //Has turret
            {
                //Face towards target position(+45 deg to deflect hive poles, etc.) + Face turret towards hive
                Vector2D targetVector = targetPose.minus(currentPose).toVector2D();
                follower.setHeading(Math.atan2(targetVector.y(),targetVector.x()) + 45f * (Math.PI / 180f)); // I assume radians?
                ((Team32514Hardware)hardware).setTargetTurretHeading(targetPose.heading());
            }
            else if(hardware instanceof Team27964Hardware) //Doesn't have turret
            {
                //Face hive
                follower.setHeading(targetPose.heading());
            }
            goTo(targetPose.toVector2D());
            while(follower.isBusy())
            {
                follower.update();
            }
        }
    }

}
