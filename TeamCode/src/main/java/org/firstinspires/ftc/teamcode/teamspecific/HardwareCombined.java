
package org.firstinspires.ftc.teamcode.teamspecific;

import android.util.Size;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.pedropathing.DummyIMULocalizer;
import org.firstinspires.ftc.teamcode.vision.Vision;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;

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

    @Override
    public float getLaunchRadius() {
        return 0;
    }

    @Override
    public float getLaunchArcLength() {
        return 0;
    }

    // drivetrain
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("motorFL");
        c.frontRightName.set("motorFR");
        c.backLeftName.set("motorBL");
        c.backRightName.set("motorBR");

        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);


        c.manualBrakeMode.set(true);
    });

    protected Follower createFollower(HardwareMap hardwareMap) {
        return new Follower(
                createLocalizer(hardwareMap),
                createDrivetrain(hardwareMap),
                null
        );
    }

    protected static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    protected static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new DummyIMULocalizer(
                hardwareMap,
                "imu",
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        );
    }
}
