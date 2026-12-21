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
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;

public class Team32514Hardware extends Hardware {
    static {
        HardwareManager.INSTANCE.registerHardware("Team 32514 Bot", Team32514Hardware::new);
    }

    private static final String TURRET_SERVO_NAME = "turretServo";
    private static final String FLOWER_NAME = " flowerServo";
    private static final String TRANSFER_NAME = "transferServo";
    private static final String FLYWHEEL_NAME = "flywheelMotor";
    private static final String BACKSPIN_NAME = "backspinMotor";
    private static final String INTAKE_NAME = "intakeMotor";

    private final Follower follower;
    private final Vision vision;

    private PIDFController turretPidController = null;
    private ServoImplEx turretServo = null;

    private final DcMotor flywheelMotor, backspinMotor, intakeMotor;

    public Team32514Hardware(HardwareMap hardwareMap) {
        createTurretPidController();

        turretServo = hardwareMap.get(ServoImplEx.class, TURRET_SERVO_NAME);
        // we need the full range of the turret servo
        turretServo.setPwmRange(new PwmControl.PwmRange(500, 2500));

        flywheelMotor = hardwareMap.get(DcMotor.class, FLYWHEEL_NAME);
        backspinMotor = hardwareMap.get(DcMotor.class, BACKSPIN_NAME);
        backspinMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeMotor = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        follower = createFollower(hardwareMap);
        vision = createVision(hardwareMap);
    }

    private float currentFireSpeed;
    private boolean isFiring;
    public void setFireSpeed(float speed)
    {
        currentFireSpeed = speed;
        flywheelMotor.setPower(Math.max(-1, Math.min(1, isFiring ? speed : 0f))); //Set speed if firing
        backspinMotor.setPower(Math.max(-1, Math.min(1, isFiring ? speed : 0f)));
    }
    public void setIntakeSpeed(float speed)
    {
        intakeMotor.setPower(Math.max(-1, Math.min(1, speed)));
    }
    public void setIsFiring(boolean b)
    {
        isFiring = b;
        flywheelMotor.setPower(Math.max(-1, Math.min(1, isFiring ? currentFireSpeed : 0f))); //Set speed if firing
        backspinMotor.setPower(Math.max(-1, Math.min(1, isFiring ? currentFireSpeed : 0f)));
    }



    private void createTurretPidController()
    {
        turretPidController = new PIDFController(PIDFCoefficientSupplier.piecewise(new PIDFCoefficientSupplier.PIDFPiecewiseNode(turretPIDFCoefficients)));
    }

    private float flywheelSpeed = 0f;
    @Override
    public void teleOpControl(Gamepad gamepad) {
        //Flywheel speed, increase with rb, decrease with lb
        float increment = 0.2f;
        flywheelSpeed += gamepad.rightBumperWasPressed() ? increment : 0f;
        flywheelSpeed -= gamepad.leftBumperWasPressed() ? increment : 0f;
        setFireSpeed(flywheelSpeed);

        //Variable intake speed with lt, might want binary later, idk
        setIntakeSpeed(gamepad.left_trigger);

        //Fire with rt
        setIsFiring(gamepad.right_trigger_pressed);

        //Change turret angle with dpad
        if (gamepad.dpadLeftWasPressed()) {
            setTargetTurretHeading(targetTurretHeading + Math.toRadians(22.5));
        }
        if (gamepad.dpadRightWasPressed()) {
            setTargetTurretHeading(targetTurretHeading - Math.toRadians(22.5));
        }
    }

    private double targetTurretHeading = 0f; //Field Relative, Radians

    public void setTargetTurretHeading(double target) {
        targetTurretHeading = target;

        final double half_range = turretMaxRange / 2;

        if (targetTurretHeading > half_range) {
            targetTurretHeading = half_range;
        }

        if (targetTurretHeading < half_range) {
            targetTurretHeading = half_range;
        }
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

    private void setTurretAngle(double angle) {
        // same thing but reversed
        angle /= (turretMaxRange / 2*Math.PI);
        angle /= 60.0/90.0;
        angle /= Math.PI;
        angle = angle * 2 + 0.5;

        turretServo.setPosition(angle);
    }


    @Override
    public void update()
    {
        turretPidController.updatePosition(readTurretAngle());
        turretPidController.setTargetPosition(targetTurretHeading - follower.getHeading());

        double pos = turretPidController.run();
        setTurretAngle(pos / (Math.PI * 2));

        // TODO follower, bulk reading
    }

    // TODO
    @Override
    public float getLaunchRadius() {
        return 0;
    }

    @Override
    public float getLaunchArcLength() {
        return 0;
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
                            RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                            RevHubOrientationOnRobot.UsbFacingDirection.UP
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
    public static Size CAMERA_SIZE = new Size(640, 480);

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
