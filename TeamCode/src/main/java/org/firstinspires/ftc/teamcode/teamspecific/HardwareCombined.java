
package org.firstinspires.ftc.teamcode.teamspecific;

import android.graphics.Color;
import android.util.Size;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.vision.Vision;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.opencv.core.Scalar;

// A combined class, since the two teams code are pretty similar
public abstract class HardwareCombined extends Hardware {
    protected final Follower follower;
    protected final Vision vision;

    protected static final Size CAMERA_SIZE = new Size(640, 480);

    protected HardwareCombined(HardwareMap hardwareMap) {
        super(hardwareMap);

        follower = createFollower(hardwareMap);
        vision = createVision(hardwareMap);
    }

    @Override
    public Follower getFollower() {
        return follower;
    }

    @Override
    public Vision getVision() {
        return vision;
    }


    protected abstract Follower createFollower(HardwareMap hardwareMap);

    protected Vision createVision(HardwareMap hardwareMap) {
        ColorBlobLocatorProcessor colorBlobLocatorProcessor = createBlobProcessor();
        AprilTagProcessor aprilTagProcessor = new AprilTagProcessor.Builder()
                .build();

        VisionPortal portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(CAMERA_SIZE)
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessors(colorBlobLocatorProcessor, aprilTagProcessor)
                .build();

        return new Vision(portal, colorBlobLocatorProcessor, aprilTagProcessor, CAMERA_SIZE);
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
}
