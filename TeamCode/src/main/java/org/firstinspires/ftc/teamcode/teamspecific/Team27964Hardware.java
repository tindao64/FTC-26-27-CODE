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
public class Team27964Hardware extends HardwareCombined {
    private final Servo transferServo;

    // there are two motors spinning the flywheel
    private final DcMotorEx flywheelMotor1;
    private final DcMotorEx flywheelMotor2;

    private final DcMotorEx intakeMotor;

    public Team27964Hardware(HardwareMap hardwareMap) {
        super(hardwareMap);


        flywheelMotor1 = hardwareMap.get(DcMotorEx.class, "flywheelMotor");

        flywheelMotor2 = hardwareMap.get(DcMotorEx.class, "backspinMotor");
        flywheelMotor2.setDirection(DcMotorSimple.Direction.REVERSE); // note: not fully sure why this needs to be reversed

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        transferServo = hardwareMap.get(Servo.class, "transferServo");


        setBlocker(true);
    }

    @Override
    public void setFlywheel(double speed) {
        flywheelMotor1.setPower(
                Math.max(-1, Math.min(1, speed))
        );

        flywheelMotor2.setPower(
                Math.max(-1, Math.min(1, speed))
        );
    }

    @Override
    public void setIntake(double speed) {
        intakeMotor.setPower(
                Math.max(-1, Math.min(1, speed))
        );
    }

    private void setBlocker(boolean closed) {
        double position = closed ? 0.4 : 0.64;
        transferServo.setPosition(position);
    }

    private final ElapsedTime fireTimer = new ElapsedTime();

    public static double fireTimeSec = 1.5;

    @Override
    public void fire() {
        fireTimer.reset();
    }

    @Override
    protected void doUpdate() {
        setBlocker(fireTimer.seconds() > fireTimeSec);
        follower.update();
    }

    @Override // wip
    public Pose3D getCameraPose() {
        return new Pose3D(
                new Position(DistanceUnit.CM, 0, 0, 0, 0),
                new YawPitchRollAngles(AngleUnit.DEGREES, 0, 0, 0, 0)
        );
    }

    @Override
    public Pose getLauncherPose() {
        return new Pose(0, 0, 0);
    }
    private static final List<Procedure> tuners = List.of(
            new MecanumTuner(),
            new Tests(
                    Team27964Hardware::createDrivetrain,
                    Team27964Hardware::createLocalizer,
                    null
            )
    );

    static {
        HardwareManager.INSTANCE.registerHardware(
                "Team 27964 Bot",
                Team27964Hardware::new,
                tuners
        );
    }
}
