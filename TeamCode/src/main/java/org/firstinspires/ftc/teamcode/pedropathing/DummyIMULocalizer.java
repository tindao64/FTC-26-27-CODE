package org.firstinspires.ftc.teamcode.pedropathing;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

public class DummyIMULocalizer implements Localizer {

    IMU imu;


    Pose pose = Pose.zero();
    MotionState motionState;

    public DummyIMULocalizer(HardwareMap hardwareMap, String imuName, RevHubOrientationOnRobot orientation) {
        imu = hardwareMap.get(IMU.class, imuName);

        imu.initialize(new IMU.Parameters(orientation));
        imu.resetYaw();

        motionState = MotionState.ofVelocity(pose, Velocity.zero());
    }

    @Override
    public void setPose(Pose pose) {
        this.pose = pose;
        motionState = motionState.withPose(pose);
    }

    @Override
    public MotionState state() {
        return motionState;
    }

    @Override
    public void update() {
        YawPitchRollAngles imuOrientation = imu.getRobotYawPitchRollAngles();

        double imuHeading = Angle.normalize(imuOrientation.getYaw(AngleUnit.RADIANS));

        setPose(pose.withHeading(imuHeading));
    }

    @Override
    public void reset() {
        imu.resetYaw();
    }
}
