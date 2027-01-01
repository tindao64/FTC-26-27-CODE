package org.firstinspires.ftc.teamcode.teamspecific;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import org.firstinspires.ftc.teamcode.pedropathing.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedropathing.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedropathing.procedures.Tests;
import org.firstinspires.ftc.teamcode.pedropathing.procedures.TwoWheelTuner;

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
        return new Follower(createLocalizer(hardwareMap), createDrivetrain(hardwareMap), createDriveAlgorithm());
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
            new TwoWheelTuner(
                    Team27964Hardware::createDrivetrain
            ),
            new ForesightTuner(
                    Team27964Hardware::createLocalizer,
                    Team27964Hardware::createDrivetrain
            ),
            new Tests(
                    Team27964Hardware::createDrivetrain,
                    Team27964Hardware::createLocalizer,
                    Team27964Hardware::createDriveAlgorithm
            )
    );


    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("motorFL");
        c.frontRightName.set("motorFR");
        c.backLeftName.set("motorBL");
        c.backRightName.set("motorBR");

        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);


        c.manualBrakeMode.set(true);
    });


    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
        c.xPodName.set("motorBL");
        c.yPodName.set("motorFL");
        c.imuName.set("imu");
        c.xPodOffset.set(-6.17643);
        c.yPodOffset.set(1.8);
        c.forwardTicksToInches.set(0.00112711963);
        c.strafeTicksToInches.set(0.00112711963);
        c.xPodDirection.set(Encoder.REVERSE);
        c.yPodDirection.set(Encoder.FORWARD);
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        )));
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        c.headingFeedback.set(Controller.proportional(1.2));
        c.forwardTranslational.set(Controller.proportional(0.08));
        c.strafeTranslational.set(Controller.proportional(0.06));
        c.coast.set(Controller.proportionalFeedforward(0.1));
        c.brake.set(Controller.proportionalFeedforward(0.0));

        c.linearBrakeCoefficients.set(Matrix.diag(0.25, 0.25));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0002, 0.0002));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.01, 0.001));

        c.maxAchievableForwardVelocity.set(45.0);
        c.maxAchievableStrafeVelocity.set(30.0);

        c.naturalForwardDeceleration.set(30.0);
        c.naturalStrafeDeceleration.set(20.0);
    });

    private static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    private static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new TwoWheelLocalizer(hardwareMap, localizerConfig);
    }

    private static Algorithm createDriveAlgorithm() {
        return new Foresight(foresightConfig);
    }


    static {
        HardwareManager.INSTANCE.registerHardware(
                "Team 27964 Bot",
                Team27964Hardware::new,
                tuners
        );
    }
}
