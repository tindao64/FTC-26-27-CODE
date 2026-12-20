package org.firstinspires.ftc.teamcode.teamspecific;

import com.pedropathing.control.PIDFCoefficientSupplier;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PIDFController;
import com.pedropathing.follower.Follower;
import com.pedropathing.ftc.localization.Encoder;
import com.pedropathing.geometry.Pose;
import android.util.Size;

import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.TwoWheelConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.vision.Vision;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;

public class Team32514Hardware extends Hardware {
    static {
        HardwareManager.INSTANCE.registerHardware("Team 32514 Bot", Team32514Hardware::new);
    }

    private final Follower follower;
    private final Vision vision;

    //TODO: one team has 2 flywheel motors(I forgot which, we would need 2 Dc motor variables)
    private final DcMotor flywheelMotor;
    private final DcMotor intakeMotor;

    private PIDFController turretPidController = null;
    private ServoImplEx turretServo = null;

    public Team32514Hardware(HardwareMap hardwareMap) {
        createTurretPidController();

        turretServo = hardwareMap.get(ServoImplEx.class, turretServoName);
        // we need the full range of the turret servo
        turretServo.setPwmRange(new PwmControl.PwmRange(500, 2500));

        follower = createFollower(hardwareMap);
        vision = createVision(hardwareMap);
        flywheelMotor = hardwareMap.get(DcMotor.class, "FlywheelMotor");
        flywheelMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor = hardwareMap.get(DcMotor.class, "IntakeMotor");
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    public void controlFireSystem(boolean increaseSpeed, boolean decreaseSpeed, boolean fire, boolean intake) {

        double increment = 0.2, launchPower = 0.6;
        if (increaseSpeed) {
            launchPower += increment;
        }
        if (decreaseSpeed) {
            launchPower -= increment;
        }

        if (fire) {
            flywheelMotor.setPower(Math.max(0, Math.min(1, launchPower)));
        }
        else {
            flywheelMotor.setPower(0);
        }
        if (intake) {
            intakeMotor.setPower(1);
        }
        else {
            intakeMotor.setPower(0);
        }
    }



    private void createTurretPidController()
    {
        turretPidController = new PIDFController(PIDFCoefficientSupplier.piecewise(new PIDFCoefficientSupplier.PIDFPiecewiseNode(turretPIDFCoefficients)));
    }


    private static final String turretServoName = "turretServo";

    private double targetTurretHeading = 0f; //Field Relative, Radians

    public void setTargetTurretHeading(double target) {
        targetTurretHeading = target;
    }

    // in robot-relative radians, with zero radians meaning forward, and positive = counterclockwise
    private double readTurretAngle() {
        // [0, 1)
        double servoPos = turretServo.getPosition();

        // shift to center
        servoPos = (servoPos - 0.5) * 2;

        // to radians
        servoPos *= Math.PI;

        // 60:90 physical gearing
        servoPos *= 60.0/90.0;

        servoPos *= (turretMaxRange / 2*Math.PI);

        return servoPos;
    }


    @Override
    public void update()
    {
        turretPidController.updatePosition(readTurretAngle());
        turretPidController.setTargetPosition(targetTurretHeading - follower.getHeading());

        double pos = turretPidController.run();
        turretServo.setPosition(pos / (Math.PI * 2));

        // TODO follower, bulk reading
    }



    // TODO Add actual constants to replace placeholders (I copy pasted values from Team27964Hardware.java)
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(9.5);

    // TODO Add actual constants to replace placeholders (I copy pasted values from Team27964Hardware.java)
    public static PathConstraints pathConstraints = new PathConstraints(0.99, 200, 1.0, 1);

    // TODO Add actual constants to replace placeholders (I copy pasted values from Team27964Hardware.java)
    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1.0)
            .rightFrontMotorName("motorFR")
            .rightRearMotorName("motorBR")
            .leftFrontMotorName("motorFL")
            .leftRearMotorName("motorBL")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE);

    // TODO Add actual constants to replace placeholders (I copy pasted values from Team27964Hardware.java)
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
            .forwardPodY(0)
            .strafePodX(0)
            .forwardTicksToInches(0.00112711963)
            .strafeTicksToInches(0.00112711963);

    public static PIDFCoefficients turretPIDFCoefficients = new PIDFCoefficients(0, 0, 0, 0);
    public static double turretMaxRange = Math.toRadians(300);
    public static Size CAMERA_SIZE = new Size(320, 240);

    private Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .twoWheelLocalizer(localizerConstants)
                .build();
    }

    // pull this out since 32514 will eventually have a limelight
    private Vision createVision(HardwareMap hardwareMap) {
        ColorBlobLocatorProcessor colorBlobLocatorProcessor = createBlobProcessor();

        VisionPortal portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(CAMERA_SIZE)
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessors(colorBlobLocatorProcessor)
                .build();


        return new Vision(portal, colorBlobLocatorProcessor, CAMERA_SIZE);
    }

    @Override
    public Follower getFollower() {
        return follower;
    }

    @Override
    public Vision getVision() {
        return vision;
    }

    // TODO Add real offset values for team 32514 as well
    @Override
    public Pose3D getCameraPose() {
        // TODO compute from turret angle
        return new Pose3D(
                new Position(DistanceUnit.CM,0,0,0,0),
                new YawPitchRollAngles(AngleUnit.DEGREES,0,0,0,0)
        );
    }

    @Override
    public Pose getLauncherPose() {
        return new Pose(); // TODO add real mounting pose
    }
}
