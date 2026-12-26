package org.firstinspires.ftc.teamcode.teamspecific;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import android.util.Size;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.pedropathing.DummyIMULocalizer;
import org.firstinspires.ftc.teamcode.pedropathing.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedropathing.procedures.Tests;
import org.firstinspires.ftc.teamcode.vision.Vision;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;

import java.util.List;

@Configurable
public class Team32514Hardware extends Hardware {
    private static final String TURRET_SERVO_NAME = "turretServo";
    private static final String FLOWER_NAME = " flowerServo";
    private static final String TRANSFER_NAME = "transferServo";
    private static final String FLYWHEEL_NAME = "flywheelMotor";
    private static final String BACKSPIN_NAME = "backspinMotor";
    private static final String INTAKE_NAME = "intakeMotor";

    private final Follower follower;
    private final Vision vision;

    private final ServoImplEx turretServo;

    private final DcMotorEx flywheelMotor, backspinMotor, intakeMotor;

    public Team32514Hardware(HardwareMap hardwareMap) {
        super(hardwareMap);

        turretServo = hardwareMap.get(ServoImplEx.class, TURRET_SERVO_NAME);
        // we need the full range of the turret servo
        turretServo.setPwmRange(turretServoPWMRange);

        flywheelMotor = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, flywheelPIDFCoefficients);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        backspinMotor = hardwareMap.get(DcMotorEx.class, BACKSPIN_NAME);
        backspinMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeMotor = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        follower = createFollower(hardwareMap);
        vision = createVision(hardwareMap);
    }

    public void setFlywheel(float speed)
    {
        flywheelMotor.setPower(Math.max(-1, Math.min(1,speed))); //Set speed if firing
        backspinMotor.setPower(Math.max(-1, Math.min(1,speed)));
    }
    public void setIntake(float speed)
    {
        intakeMotor.setPower(Math.max(-1, Math.min(1, speed)));
    }
    public void fire() {
      //TODO control servo blocker
    }

    private float flywheelSpeed = 0f;
    private final Gamepad oldGamepad = new Gamepad();

    @Override
    public void teleOpControl(Gamepad gamepad) {
        //Flywheel speed, increase with rb, decrease with lb
        float increment = 0.2f;
        flywheelSpeed += gamepad.rightBumperWasPressed() ? increment : 0f;
        flywheelSpeed -= gamepad.leftBumperWasPressed() ? increment : 0f;
        setFlywheel(flywheelSpeed);

        //Variable intake speed with lt, might want binary later, idk
        setIntake(gamepad.left_trigger);

        //Fire with rt
        if(gamepad.right_trigger_pressed && !oldGamepad.right_trigger_pressed) {
            fire();
        }

        //Change turret angle with dpad
        if (gamepad.dpad_left && !oldGamepad.dpad_left) {
            setTargetTurretHeading(targetTurretHeading + Math.toRadians(22.5));
        }
        if (gamepad.dpad_right && !oldGamepad.dpad_right) {
            setTargetTurretHeading(targetTurretHeading - Math.toRadians(22.5));
        }

        oldGamepad.copy(gamepad);
    }

    public static double targetTurretHeading = 0f; //Field Relative, Radians

    public void setTargetTurretHeading(double target) {
        targetTurretHeading = target;

        final double half_range = turretServoRange / 2;

        if (targetTurretHeading > half_range) {
            targetTurretHeading = half_range;
        }

        if (targetTurretHeading < -half_range) {
            targetTurretHeading = -half_range;
        }
    }

    // in robot-relative radians, with zero radians meaning forward, and positive = counterclockwise
    private double readTurretAngle() {
        // [0, 1)
        double servoPos = turretServo.getPosition();

        servoPos *= (turretServoRange / (2*Math.PI));

        // shift to center
        servoPos = (servoPos - 0.5) * 2;

        // to radians
        servoPos *= Math.PI;

        // 60:90 physical gearing
        servoPos *= 60.0/90.0;



        return servoPos;
    }

    // robot-relative
    private void setTurretAngle(double angle) {
        // same thing but reversed
        angle /= (turretServoRange / (2*Math.PI));
        angle /= 60.0/90.0;
        angle /= Math.PI;
        angle = angle / 2 + 0.5;

        turretServo.setPosition(angle);
    }


    @Override
    protected void doUpdate()
    {
        double robotHeading = Angle.normalizeSigned(follower.pose().heading());
        double targetTurretAngle = targetTurretHeading - robotHeading;
        setTurretAngle(targetTurretAngle);


        follower.update();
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

    public static com.qualcomm.robotcore.hardware.PIDFCoefficients flywheelPIDFCoefficients = new com.qualcomm.robotcore.hardware.PIDFCoefficients(200, 3, 5.1, 12.8);
    public static double turretServoRange = Math.toRadians(351);
    public static PwmControl.PwmRange turretServoPWMRange = new PwmControl.PwmRange(525, 2475);
    public static Size CAMERA_SIZE = new Size(640, 480);


    private Follower createFollower(HardwareMap hardwareMap) {
        return new Follower(createLocalizer(hardwareMap), createDrivetrain(hardwareMap), null);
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
        return null;
    }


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

    private static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    private static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new DummyIMULocalizer(hardwareMap, "imu", new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        ));
    }


    private static final List<Procedure> tuners = List.of(
            new MecanumTuner(),
            new Tests(Team32514Hardware::createDrivetrain, Team32514Hardware::createLocalizer, null)
    );

    static {
        HardwareManager.INSTANCE.registerHardware("Team 32514 Bot", Team32514Hardware::new, tuners);
    }
}
