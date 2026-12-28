package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.utils.Angle;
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

    private final Hardware hardware;
    private final Vision vision;
    private final Follower follower;

    public HiveAiming(Hardware hardware) {
        this.hardware = hardware;
        this.vision = hardware.getVision();
        this.follower = hardware.getFollower();
    }

    // Get goal pose in field space(global space)
    public Pose3D getGoalPose() {
        GoalSide side = GoalSide.Audience; //Take a 50/50, it'll see an april tag then anyway
        ArrayList<AprilTagDetection> detections = vision.aprilTagProcessor.getDetections();
        AprilTagDetection detection = null;
        Pose3D robotpose3d = poseToPose3D(follower.pose());

        for (AprilTagDetection d : detections) {
            //Is goal, not single tag and either detection is null or it is more scorable.
            if (d instanceof AprilTagClusterDetection && ((AprilTagClusterDetection) d).metadata.name.charAt(0) == GameState.INSTANCE.teamColor.name().charAt(0)) {
                if (Math.abs(d.ftcPose.roll) < 90f /*Is apriltag scorable*/ /*Black magic from docs*/) {
                    detection = d;
                } else {
                    //If it isn't up on our side then it must be the other side, find correct hardcoded position based on cam pos
                    side = robotpose3d.getPosition().y > 70.75f /* Middle of field*/ ? GoalSide.Audience : GoalSide.Team;
                }
            }
        }
        Pose3D pose;
        if(detection == null) {
            //If it isn't on our side then it must be on the other(use previous var to calc opposite position)
            pose = side == GoalSide.Audience ? audiencePos : teamPos;
        }
        else {
            //Return field pose of detected tag
            pose = add(hardware.normalizeCameraPose(aprilTagPoseFtcToPose3D(detection.ftcPose)), robotpose3d);
        }
        return pose;
    }



    //return the target position of the robot in order to score
    // field relative??
    public Pose getShootingPose() {
        float arcLength = hardware.getLaunchArcLength();
        Pose goalPose = pose3DToPose(getGoalPose());
        //Center of arc
        Vector2D circleCenter = goalPose.toVector2D();
        Vector2D robotPose = follower.pose().toVector2D();
        Vector2D goalToRobot = robotPose.minus(circleCenter);

        goalToRobot = goalToRobot.normalized();
        double angle = Math.atan2(goalToRobot.y(), goalToRobot.x());
        double goalHeading = goalPose.heading();

        double goalThresh = Angle.normalize(goalHeading + Math.PI);

        if (Math.abs(angle - goalHeading) < arcLength) {
            //Within arc, just roll with it
            Pose p = vectorToPose(circleCenter.plus(goalToRobot).times(hardware.getLaunchRadius()));
            return p.withHeading((angle + Math.PI) % 2 * Math.PI);
        } else {
            //Not within arc, clamp it
            double clampedAngle = angle < goalThresh ? arcLength : -arcLength;
            double y = Math.sin(clampedAngle);
            double x = Math.cos(clampedAngle);
            Vector2D v = Vector2D.cartesian(x, y);

            Pose p = vectorToPose(circleCenter.plus(v.times(hardware.getLaunchRadius())));
            double direction = clampedAngle + Math.PI;

            return p.withHeading(direction);
        }
    }
}