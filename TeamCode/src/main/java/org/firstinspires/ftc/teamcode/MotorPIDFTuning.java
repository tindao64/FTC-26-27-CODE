package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.List;


@Configurable
@TeleOp(name = "Motor PIDF Tuning")
public class MotorPIDFTuning extends LinearOpMode {
    private static final TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

    public static class MotorPIDFTuner {
        @IgnoreConfigurable
        DcMotorEx motor;
        @IgnoreConfigurable
        String name;

        public PIDFCoefficients coefficients = new PIDFCoefficients(0.0, 0.0, 0.0, 0.0);

        public double targetVelocityRpm = 0.0;


        // change detection
        @IgnoreConfigurable
        private PIDFCoefficients prevCoefficients = new PIDFCoefficients();

        @IgnoreConfigurable
        private double prevVelocity = 0.0;

        public MotorPIDFTuner(String name) {
            this.name = name;
        }

        public void init(HardwareMap hardwareMap) {
            motor = hardwareMap.get(DcMotorEx.class, name);
            motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
            motor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, coefficients);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        public void update() {
            if (coefficients.p != prevCoefficients.p
                || coefficients.i != prevCoefficients.i
                || coefficients.d != prevCoefficients.d
                || coefficients.f != prevCoefficients.f) {
                prevCoefficients.p = coefficients.p;
                prevCoefficients.i = coefficients.i;
                prevCoefficients.d = coefficients.d;
                prevCoefficients.f = coefficients.f;

                motor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, coefficients);
            }

            if (targetVelocityRpm != prevVelocity) {
                prevVelocity = targetVelocityRpm;

                motor.setVelocity(targetVelocityRpm * 6, AngleUnit.DEGREES);
            }


            double currentVelocityRpm = motor.getVelocity(AngleUnit.DEGREES) / 6;
            telemetryM.addData(name + " error", targetVelocityRpm - currentVelocityRpm);
        }
    }



    public static MotorPIDFTuner intake = new MotorPIDFTuner("intakeMotor");
    public static MotorPIDFTuner flywheel = new MotorPIDFTuner("flywheelMotor");
    public static MotorPIDFTuner backspin = new MotorPIDFTuner("backspinMotor");
    public static List<MotorPIDFTuner> motors = List.of(intake, flywheel, backspin);


    @Override
    public void runOpMode() {
        for (MotorPIDFTuner motorPIDFTuner : motors) {
            motorPIDFTuner.init(hardwareMap);
        }

        waitForStart();

        while (opModeIsActive()) {
            for (MotorPIDFTuner motorPIDFTuner : motors) {
                motorPIDFTuner.update();
            }

            telemetryM.update(telemetry);
        }
    }
}
