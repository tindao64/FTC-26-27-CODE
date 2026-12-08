package org.firstinspires.ftc.teamcode.teamspecific;

import com.pedropathing.control.PIDFCoefficientSupplier;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PIDFController;
import com.pedropathing.follower.Follower;
import com.pedropathing.ftc.localization.Encoder;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.vision.Vision;

public class Team32514Hardware extends Hardware{

    static {
        HardwareManager.INSTANCE.registerHardware("Team 32514 Bot", Team32514Hardware::new);
    }
    private PIDFController turretPidController = null;
    private Encoder turretFeedbackEncoder = null;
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
    private final String turretFeedbackEncoderName = "turretFeedbackEncoderName";
    private final String turretServoName = "turretServo";

    public Encoder getTurretFeedbackEncoder(HardwareMap map) // Maybe should have a createTurretFeedbackEncoder + a variable, same for others, idk
    {
        if(turretFeedbackEncoder == null)
            turretFeedbackEncoder = map.get(Encoder.class,turretFeedbackEncoderName); //Does the Encoder class work like this?
        return turretFeedbackEncoder;
    }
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
        Encoder encoder = getTurretFeedbackEncoder(map);
        encoder.update();
        encoderValue += encoder.getDeltaPosition();
        controller.updatePosition(encoderValue);
        return encoderValue + follower.getHeading();
    }
    public double encoderValue = 0;

    //Should be called in some kind of main loop, takes in encoder readings, robot heading, target turret heading, runs PIDF + sets servo
    public void updateTurretHeading(Follower follower,HardwareMap map) //Shouldn't there be a variable somewhere to hold a reference to follower? I'm just gonna make it an arg for now
    {
        PIDFController controller = getTurretPidController();
        Encoder encoder = getTurretFeedbackEncoder(map);
        encoder.update();
        encoderValue += encoder.getDeltaPosition(); //Is this since last read? Probably, gonna assume so
        controller.updatePosition(encoderValue);
        setTurretHeading(targetTurretHeading - follower.getHeading());
        Servo servo = getTurretServo(map);
        double pos = controller.run();
        servo.setPosition(pos / (Math.PI * 2));
    }
    @Override
    public Follower createFollower(HardwareMap hardwareMap) {
        return null;
    }

    @Override
    public Vision createVision(HardwareMap hardwareMap) {
        return null;
    }

    @Override
    public Pose3D getCameraMountingPose() {
        return null;
    }
    @Override
    public Pose getLaunchMountingPose() {
        return new Pose(); // TODO add real mounting pose
    }
}
