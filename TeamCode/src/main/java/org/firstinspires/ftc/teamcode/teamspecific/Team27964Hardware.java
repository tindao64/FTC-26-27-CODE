package org.firstinspires.ftc.teamcode.teamspecific;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.tuning.autotune.Procedure;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.pedropathing.DummyIMULocalizer;
import org.firstinspires.ftc.teamcode.pedropathing.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedropathing.procedures.Tests;

import java.util.List;

@Configurable
public class Team27964Hardware extends HardwareCombined {
    // there are two motors spinning the flywheel
    private final DcMotorEx flywheelMotor1;
    private final DcMotorEx flywheelMotor2;

    private final DcMotorEx intakeMotor;
    private final DcMotorEx transferMotor;

    public Team27964Hardware(HardwareMap hardwareMap) {
        super(hardwareMap);


        flywheelMotor1 = hardwareMap.get(DcMotorEx.class, "flywheelMotor1");
        flywheelMotor2 = hardwareMap.get(DcMotorEx.class, "flywheelMotor2");

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");

        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void setFlywheel(double speed) {
        double flywheelPower = Math.max(-1, Math.min(1, speed));

        flywheelMotor1.setPower(flywheelPower);
        flywheelMotor2.setPower(flywheelPower);
    }

    @Override
    public void setIntake(double speed) {
        intakeMotor.setPower(
                Math.max(-1, Math.min(1, speed))
        );
    }

    private final ElapsedTime fireTimer = new ElapsedTime();

    public static double fireTimeSec = 1.5;

    @Override
    public void fire() {
        fireTimer.reset();
    }

    @Override
    protected void doUpdate() {
        if (fireTimer.seconds() > fireTimeSec) {
            transferMotor.setPower(0.0);
        } else {
            transferMotor.setPower(1.0);
        }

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
    public float getLaunchRadius() {
        return 0;
    }

    @Override
    public float getLaunchArcLength() {
        return 0;
    }

    @Override
    protected Follower createFollower(HardwareMap hardwareMap) {
        return new Follower(createLocalizer(hardwareMap), createDrivetrain(hardwareMap), null);
    }



    // bizzare recursion bug in Panels, so make it private final for now
    private final static Vector2D launcherOffset = Vector2D.cartesian(0, 0); // relative to center of robot, +X is forward/+Y left, TODO

    @Override
    public Pose getLauncherPose() {
        Pose robotPose = follower.pose();

        Vector2D rotatedLauncherOffset = launcherOffset.rotate(robotPose.heading());

        return robotPose.plus(rotatedLauncherOffset.toPose());
    }
    private static final List<Procedure> tuners = List.of(
            new MecanumTuner(),
            new Tests(
                    Team27964Hardware::createDrivetrain,
                    Team27964Hardware::createLocalizer,
                    null
            )
    );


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



    protected static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    protected static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new DummyIMULocalizer(
                hardwareMap,
                "imu",
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        );
    }


    static {
        HardwareManager.INSTANCE.registerHardware(
                "Team 27964 Bot",
                Team27964Hardware::new,
                tuners
        );
    }
}
