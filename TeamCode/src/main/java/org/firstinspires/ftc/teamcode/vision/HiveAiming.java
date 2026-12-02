package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import org.firstinspires.ftc.teamcode.GameState;
import org.firstinspires.ftc.teamcode.teamspecific.Hardware;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.ArrayList;

import static org.firstinspires.ftc.teamcode.Utilities.*;

public class HiveAiming {

    public enum GoalSide {
        Audience,
        Team
    }

    private Hardware hardware;
    private Vision vision;
    private Follower follower;
    double arclength = 0.3926f /*22.5 degrees because 22.5*2 = 45 for estimate*/; // radians either direction from the goal

    public HiveAiming(Hardware hardware, Vision vision, Follower follower) {
        this.hardware = hardware;
        this.vision = vision;
        this.follower = follower;
    }

    // Get goal pose in field space(global space)
    public Pose3D getGoalPose() {
        GoalSide side = null;
        ArrayList<AprilTagDetection> detections = vision.aprilTagProcessor.getDetections();
        AprilTagDetection detection = null;
        Pose3D robotpose3d = getRobotPose3D(follower);
        for (AprilTagDetection d : detections) {
            //Is goal, not single tag and either detection is null or it is more scorable.
            if (d instanceof AprilTagClusterDetection && ((AprilTagClusterDetection) d).metadata.name.charAt(0) == GameState.INSTANCE.teamColor.name().charAt(0)) {
                if (Math.abs(d.ftcPose.roll) < 90f /*Is april tag scorable*/ /*Black magic from docs*/) {
                    detection = d;
                } else {
                    //If it isn't up on our side then it must be the other side, find correct hardcoded position based on cam pos
                    side = robotpose3d.getPosition().y > 70.75f /* Middle of field*/ ? GoalSide.Audience : GoalSide.Team;
                }
            }
        }
        Pose3D pose;
        if(side == null)
        {
            //Didn't see any april tag clusters
            //Take a 50/50, it'll see an april tag then anyway
            side = GoalSide.Audience; // Why not
        }
        if(detection == null) {
            //If it isnt on our side then it must be on the other(use previous var to calc opposite position)
            pose = GetGoalPoseWithoutTracking(side);
        }
        else {
            //Return field pose of detected tag
            pose = add(hardware.normalizeCameraPose(detection.robotPose), robotpose3d);
        }
        return pose;
    }



    //return the target position of the robot in order to score
    public Pose getShootingPose() throws Exception {
        Pose GoalPose = Pose3DToPose(getGoalPose());
        //Center of arc
        Vector circlecenter = PoseToVector(GoalPose);
        Vector robotpose = PoseToVector(Pose3DToPose(getRobotPose3D(follower)));
        Vector goal2robot = robotpose.minus(circlecenter);
        goal2robot = goal2robot.normalize();
        double angle = Math.atan2(goal2robot.getYComponent(), goal2robot.getXComponent());
        double goalHeading = GoalPose.getHeading();
        double goalThresh = goalHeading + Math.PI;
        goalThresh %= Math.PI * 2;
        if (Math.abs(angle - goalHeading) < arclength) {
            //Within arc, just roll with it
            Pose p = VectorToPose(circlecenter.plus(goal2robot));
            p = p.setHeading(angle + Math.PI);
            return p;
        } else {
            //Not wihin arc, clamp it
            double clampedangle = angle < goalThresh ? arclength : -arclength;
            double y = Math.sin(clampedangle);
            double x = Math.cos(clampedangle);
            Vector v = new Vector(x, y);
            Pose p = VectorToPose(circlecenter.plus(v));
            double direction = clampedangle + Math.PI;
            p = p.setHeading(direction);
            return p;
        }

    }


}
