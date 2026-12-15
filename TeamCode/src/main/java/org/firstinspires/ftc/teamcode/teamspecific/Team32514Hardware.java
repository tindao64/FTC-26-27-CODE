package org.firstinspires.ftc.teamcode.teamspecific;

import com.pedropathing.control.PIDFCoefficientSupplier;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PIDFController;
import com.pedropathing.follower.Follower;
import com.pedropathing.ftc.localization.Encoder;
import com.pedropathing.geometry.Pose;
import android.graphics.Color;
import android.util.Size;

import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.Encoder;
import com.pedropathing.ftc.localization.constants.TwoWheelConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.vision.Vision;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.opencv.core.Scalar;

public class Team32514Hardware extends Hardware {
    static {
        HardwareManager.INSTANCE.registerHardware("Team 32514 Bot", Team32514Hardware::new);
    }
    private PIDFController turretPidController = null;
    private Servo turretServo = null;
    private void createTurretPidController()
    {
        turretPidController = new PIDFController(
                PIDFCoefficientSupplier.piecewise(
                        new PIDFCoefficientSupplier.PIDFPiecewiseNode(
                                new PIDFCoefficients(
                                        1.3, //Taken from 27964 follower contructor TODO: tweak values
                                        0.01,
                                        0.1,
                                        0.03
                                )
                        )
                ));
    }
    private final String turretServoName = "turretServo";
    public PIDFController getTurretPidController()
    {
        if(turretPidController != null) createTurretPidController();
        return turretPidController;
    }
    public Servo getTurretServo(HardwareMap map)
    {
        if(turretServo == null)
            turretServo = map.get(Servo.class,turretServoName);
        return turretServo;
    }

    public double targetTurretHeading = 0f; //Field Relative, Radians, can be updated to change turret heading, don't need a method

    private void setTurretHeading(double heading/*Robot Relative, Radians*/)
    {
        PIDFController controller = getTurretPidController();
        controller.setTargetPosition(heading);
    }
    public double getCurrentTurretHeading(Follower follower, HardwareMap map) // Radians, Field Relative
    {
        PIDFController controller = getTurretPidController();
        Servo servo = getTurretServo(map);
        controller.updatePosition(servo.getPosition());
        return servo.getPosition() + follower.getHeading();
    }

    //Should be called in some kind of main loop, takes in encoder readings, robot heading, target turret heading, runs PIDF + sets servo
    public void updateTurretHeading(Follower follower,HardwareMap map) //Shouldn't there be a variable somewhere to hold a reference to follower? I'm just gonna make it an arg for now
    {
        PIDFController controller = getTurretPidController();
        controller.updatePosition(turretServo.getPosition());
        setTurretHeading(targetTurretHeading - follower.getHeading());
        Servo servo = getTurretServo(map);

        double pos = controller.run();
        servo.setPosition(pos / (Math.PI * 2));
    }
    // TODO Add actual constants to replace placeholders (I copy pasted values from Team27964Hardware.java)
    public FollowerConstants followerConstants = new FollowerConstants()
            .mass(9.5)
            .headingPIDFCoefficients(new PIDFCoefficients(1.3, 0.01, 0.1, 0.03))
            .forwardZeroPowerAcceleration(-35.8469744119)
            .lateralZeroPowerAcceleration(-36.2191936259)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.1, 0.0001, 0.01, 0.01));

    // TODO Add actual constants to replace placeholders (I copy pasted values from Team27964Hardware.java)
    public PathConstraints pathConstraints = new PathConstraints(0.99, 200, 0.75, 1);

    // TODO Add actual constants to replace placeholders (I copy pasted values from Team27964Hardware.java)
    public MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1.0)
            .rightFrontMotorName("motorFR")
            .rightRearMotorName("motorBR")
            .leftFrontMotorName("motorFL")
            .leftRearMotorName("motorBL")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .xVelocity(30.557338823259926)
            .yVelocity(25.005798396918625);

    // TODO Add actual constants to replace placeholders (I copy pasted values from Team27964Hardware.java)
    public TwoWheelConstants localizerConstants = new TwoWheelConstants()
            .forwardEncoder_HardwareMapName("motorBL")
            .strafeEncoder_HardwareMapName("motorFL")
            .IMU_HardwareMapName("imu")
            .IMU_Orientation(
                    new RevHubOrientationOnRobot(
                            RevHubOrientationOnRobot.LogoFacingDirection.UP,
                            RevHubOrientationOnRobot.UsbFacingDirection.RIGHT
                    )
            )
            .forwardEncoderDirection(Encoder.FORWARD)
            .strafeEncoderDirection(Encoder.FORWARD)
            .forwardPodY(2.713749533404666)
            .strafePodX(-11.011891248590807)
            .forwardTicksToInches(0.00112711963)
            .strafeTicksToInches(0.00112711963);

    // constructors in this class were taken from Team27964, just for a start
    @Override
    public Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .twoWheelLocalizer(localizerConstants)
                .build();
    }

    // TODO: Values are possibly inaccurate, just ripped straight out from Team27964Hardware.
    public static final Size CAMERA_SIZE = new Size(320, 240);


    // TODO Add real offset values for team 32514 as well
    @Override
    public Pose3D getCameraMountingPose() {
        return new Pose3D(
                new Position(DistanceUnit.CM,0,0,0,0),
                new YawPitchRollAngles(AngleUnit.DEGREES,0,0,0,0)
        );
    }

    private VisionPortal.Builder createVisionPortalBuilder(HardwareMap hardwareMap) {
        return new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(CAMERA_SIZE)
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG);
    }

    // TODO: The values could possibly be inaccurate for this team (Currently same as Team27964Hardware)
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

    // Again, copy pasted from Team27964Hardware
    @Override
    public Vision createVision(HardwareMap hardwareMap) {
        ColorBlobLocatorProcessor colorBlobProcessor = createBlobProcessor();
        VisionPortal visionPortal = createVisionPortalBuilder(hardwareMap)
                .addProcessors(colorBlobProcessor)
                .build();

        return new Vision(visionPortal, colorBlobProcessor, CAMERA_SIZE);
    }
    @Override
    public Pose getLaunchMountingPose() {
        return new Pose(); // TODO add real mounting pose
    }
}
