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
import com.qualcomm.robotcore.hardware.configuration.ServoFlavor;
import com.qualcomm.robotcore.hardware.configuration.annotations.DeviceProperties;
import com.qualcomm.robotcore.hardware.configuration.annotations.ServoType;
import com.qualcomm.robotcore.util.ElapsedTime;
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
    private final Follower follower;
    private final Vision vision;

    private final ServoImplEx turretServo;

    private final Servo transferServo;

    private final DcMotorEx flywheelMotor, backspinMotor, intakeMotor;

    @ServoType(
            flavor = ServoFlavor.STANDARD,
            usPulseLower = 525,
            usPulseUpper = 2475
    )
    @DeviceProperties(
            name = "32514 Turret Servo",
            xmlTag = "TurretServo32514"
    )
    public interface TurretServo {
    }

    public Team32514Hardware(HardwareMap hardwareMap) {
        super(hardwareMap);

        turretServo = hardwareMap.get(ServoImplEx.class, "turretServo");

        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheelMotor");
        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(100, 3, 0, 12.8));
        flywheelMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        backspinMotor = hardwareMap.get(DcMotorEx.class, "backspinMotor");
        backspinMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(1, 3, 0, 15.2));
        backspinMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        intakeMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(10, 3, 0, 14));
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        transferServo = hardwareMap.get(Servo.class, "transferServo");

        follower = createFollower(hardwareMap);
        vision = createVision(hardwareMap);



        setBlocker(true);
        setTurretAngle(0);
    }

    @Override
    public void setFlywheel(double speed)
    {
        flywheelMotor.setPower(Math.max(-1, Math.min(1,speed))); //Set speed if firing
        backspinMotor.setPower(Math.max(-1, Math.min(1,speed)));
    }

    @Override
    public void setIntake(double speed)
    {
        intakeMotor.setPower(Math.max(-1, Math.min(1, speed)));
    }

    public void fire() {
        // will actually update the servo in update()
        fireTimer.reset();
    }

    private void setBlocker(boolean closed) {
        double position = (closed ? 0.4 : 0.64);

        transferServo.setPosition(position);
    }

    // This lets us asynchronously control the blocker servo
    // If this is less than X seconds, then the blocker should be open,
    // otherwise the blocker should be closed (blocking)
    private final ElapsedTime fireTimer = new ElapsedTime();
    public static double fireTimeSec = 1.5;

    @Override
    public void teleOpControl(Gamepad gamepad) {
        // Change turret angle with dpad L/R
        if (gamepad.dpadLeftWasPressed()) {
            setTargetTurretHeading(targetTurretHeading + Math.toRadians(22.5));
        }

        if (gamepad.dpadRightWasPressed()) {
            setTargetTurretHeading(targetTurretHeading - Math.toRadians(22.5));
        }
    }

    public static double targetTurretHeading = 0f; //Field Relative, Radians

    public void setTargetTurretHeading(double target) {
        double turretRange = turretServoRange * 60.0/90.0;

        double halfRange = turretRange / 2;

        if (target > halfRange) {
            target = halfRange;
        }

        if (target < -halfRange) {
            target = -halfRange;
        }

        targetTurretHeading = target;
    }

    // in robot-relative radians, with zero radians meaning forward, and positive = counterclockwise
    private double readTurretAngle() {
        // TODO read ADC pin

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


        setBlocker(fireTimer.seconds() > fireTimeSec);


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

    public static double turretServoRange = Math.toRadians(351);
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
