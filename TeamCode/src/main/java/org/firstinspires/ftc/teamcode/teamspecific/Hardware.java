package org.firstinspires.ftc.teamcode.teamspecific;


import static org.firstinspires.ftc.teamcode.Utilities.sub;

import android.graphics.Color;
import android.util.Size;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.vision.Vision;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.opencv.core.Scalar;

public abstract class Hardware {


    public Hardware(HardwareMap map)
    {
    follower = createFollower(map);
    vision = createVision(map);
    }

    public Follower follower;
    public Vision vision;

    // Creates a follower for this robot
    public abstract Follower createFollower(HardwareMap hardwareMap);

    public static final Size CAMERA_SIZE = new Size(320, 240);
    // Returns a fully tuned Vision containing all needed processors
    public Vision createVision(HardwareMap hardwareMap) {
        ColorBlobLocatorProcessor colorBlobProcessor = createBlobProcessor();
        VisionPortal visionPortal = createVisionPortalBuilder(hardwareMap)
                .addProcessors(colorBlobProcessor)
                .build();

        return new Vision(visionPortal, colorBlobProcessor, CAMERA_SIZE);
    }
    private VisionPortal.Builder createVisionPortalBuilder(HardwareMap hardwareMap) {
        return new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(CAMERA_SIZE)
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG);
    }

    //Offset of robot -> camera
    public abstract Pose3D getCameraMountingPose();

    public abstract Pose getLaunchMountingPose();

    //Normalize a pose relative to the camera's position
    public Pose3D normalizeCameraPose(Pose3D p) {
        return sub(p,getCameraMountingPose());
    }
    private ColorBlobLocatorProcessor createBlobProcessor() {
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



        //Position that the robot will be in if the launcher has this pose
    public Pose normalizeLaunchPose(Pose p) { return sub(p,getLaunchMountingPose()); }
}
