package org.firstinspires.ftc.teamcode.teamspecific;


import android.util.Size;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.Encoder;
import com.pedropathing.ftc.localization.constants.TwoWheelConstants;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import org.firstinspires.ftc.teamcode.vision.BallDetectionProcessor;
import org.firstinspires.ftc.teamcode.vision.Vision;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;

@Configurable
class Team27964Hardware extends Hardware {
    static {
        HardwareManager.INSTANCE.registerHardware("Team 27964 Bot", Team27964Hardware::new);
    }

    private final Follower follower;
    private final Vision vision;
    //TODO: one team has 2 flywheel motors(I forgot which, we would need 2 Dc motor variables)
    private final DcMotor flywheelMotor;
    private final DcMotor intakeMotor;



    public Team27964Hardware(HardwareMap hardwareMap) {
        super(hardwareMap);

        follower = createFollower(hardwareMap);
        vision = createVision(hardwareMap);
        flywheelMotor = hardwareMap.get(DcMotor.class, "FlywheelMotor");
        flywheelMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor = hardwareMap.get(DcMotor.class, "IntakeMotor");
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
    }
    public void setFlywheel(float speed)
    {
        flywheelMotor.setPower(Math.max(-1, Math.min(1,speed))); //Set speed if firing
    }
    public void setIntake(float speed)
    {
        intakeMotor.setPower(Math.max(-1, Math.min(1, speed)));
    }
    public void fire()
    {
        //TODO fire with whatever in the world 27964 is using for fire mechanism
    }
    // make these public static so we can configure them in Panels
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(9.5)
            .headingPIDFCoefficients(new PIDFCoefficients(1.3, 0.01, 0.1, 0.03))
            .forwardZeroPowerAcceleration(-35.8469744119)
            .lateralZeroPowerAcceleration(-36.2191936259)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.1, 0.0001, 0.01, 0.01));

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 200, 0.75, 1);

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1.0)
            .rightFrontMotorName("motorFR")
            .rightRearMotorName("motorBR")
            .leftFrontMotorName("motorFL")
            .leftRearMotorName("motorBL")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .xVelocity(30.557338823259926)
            .yVelocity(25.005798396918625);

    public static TwoWheelConstants localizerConstants = new TwoWheelConstants()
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

    public static Size CAMERA_SIZE = new Size(320, 240);



    private Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .twoWheelLocalizer(localizerConstants)
                .build();
    }

    @Override
    public Follower getFollower() {
        return follower;
    }

    @Override
    public Vision getVision() {
        return vision;
    }


    // TODO Add real offset values for team 27964
    @Override
    public Pose3D getCameraPose() {
        return new Pose3D(
                new Position(DistanceUnit.CM, 0, 0, 0, 0),
                new YawPitchRollAngles(AngleUnit.DEGREES, 0, 0, 0, 0)
        );
    }

    // TODO Add real offset values for team 27964
    @Override
    public Pose3D getLauncherMountingPose() {
        return new Pose3D(
                new Position(DistanceUnit.CM, 0, 0, 10, 0),
                new YawPitchRollAngles(AngleUnit.DEGREES, 0, 0, 0, 0)
        );
    }

    // TODO Add real radius for team 27964
    @Override
    public float getLaunchRadius() {
        return 1f;
    }

    @Override
    public float getLaunchArcLength() {
        return 0.3926f; /*22.5 degrees because 22.5*2 = 45 for estimate*/ //TODO tweak for good shooting
    }

    private AprilTagProcessor createAprilTagProcessor() {
        return new AprilTagProcessor.Builder()
                .setNumThreads(4)
                .build();
    }

    @Override
    protected void doUpdate() {
        follower.update();
    }

    public Vision createVision(HardwareMap hardwareMap) {
        ColorBlobLocatorProcessor colorBlobProcessor = createBlobProcessor();
        AprilTagProcessor aprilTagProcessor = createAprilTagProcessor();
        BallDetectionProcessor ballDetectionProcessor = new BallDetectionProcessor.Builder()
                .setBlobProcessor(colorBlobProcessor)
                .setCameraPos(getCameraMountingPose())
                .build();

        VisionPortal visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(CAMERA_SIZE)
                .addProcessors(colorBlobProcessor, aprilTagProcessor)
                .build();

        return new Vision(visionPortal, colorBlobProcessor, aprilTagProcessor, ballDetectionProcessor, CAMERA_SIZE);
    }
}
