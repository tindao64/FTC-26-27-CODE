package org.firstinspires.ftc.teamcode.teamspecific;


import static org.firstinspires.ftc.teamcode.Utilities.sub;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.vision.Vision;

import java.util.List;

public abstract class Hardware {
    protected Hardware(HardwareMap hardwareMap) {
        // setup bulk reading

        allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        updateBulkReading();
    }

    public abstract Follower getFollower();
    public abstract Vision getVision();

    // Camera pose relative to robot
    public abstract Pose3D getCameraPose();

    // The returned heading indicates the direction of ball shooting
    // relative to robot
    public abstract Pose getLauncherPose();


    // call this thing in a loop!
    public final void update() {
        updateBulkReading();
        doUpdate();
    }

    protected abstract void doUpdate();


    public abstract void setFlywheel(double speed);
    public abstract void setIntake(double speed);
    public abstract void fire(); //Can either set servo blocker or set the flywheel speed directly depending on team
    // converts a camera-relative pose to a robot-relative pose
    public Pose3D normalizeCameraPose(Pose3D p) {
        return sub(p, getCameraPose());
    }

    // Converts a launcher-relative pose to a robot-relative pose
    public Pose normalizeLaunchPose(Pose p) { return sub(p, getLauncherPose()); }


    // Team-specific custom hardware control in teleop
    public void teleOpControl(Gamepad gamepad) {
    }




    //Meters from the launcher to the goal in order to score
    public abstract float getLaunchRadius();
    public abstract float getLaunchArcLength(); // radians either direction from the goal

    private List<LynxModule> allHubs;

    private void updateBulkReading() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }
}
