package org.firstinspires.ftc.teamcode.teamspecific;


import static org.firstinspires.ftc.teamcode.Utilities.sub;

import android.graphics.Color;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.vision.Vision;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.opencv.core.Scalar;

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
    //TODO pull in bulk reading and follower.update out of the (very clunky) FollowerLinearOpMode
    // and put it in here
    public final void update() {
        updateBulkReading();
        doUpdate();
    }

    protected abstract void doUpdate();


    public abstract void setFlywheel(float speed);
    public abstract void setIntake(float speed);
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



    // Note i put this here since both teams have the same ball detection camera.
    // should probably move somewhere better
    protected ColorBlobLocatorProcessor createBlobProcessor() {
        ColorBlobLocatorProcessor colorBlobProcessor = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(
                        new ColorRange(
                                ColorSpace.HSV,
                                new Scalar(25, 100, 100),   // HSV Low
                                new Scalar(35, 255, 255)    // HSV High
                        )
                )
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setDrawContours(true)
                .setBoxFitColor(0)
                .setCircleFitColor(Color.rgb(0, 255, 0))
                .setBlurSize(5)
                .setDilateSize(15)
                .setErodeSize(15)
                .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)
                .build();

        // TODO!!: Lazy application of blob filters only on request. Benchmark?

        // Removes small or enormous blobs
        colorBlobProcessor.addFilter(new ColorBlobLocatorProcessor.BlobFilter(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA,
                50,
                20000
        ));

        return colorBlobProcessor;
    }

    //Meters from the launcher to the goal in order to score
    public abstract float getLaunchRadius();
    public abstract float getLaunchArcLength(); // radians either direction from the goal

    private List<LynxModule> allHubs;

    private final void updateBulkReading() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }
}
