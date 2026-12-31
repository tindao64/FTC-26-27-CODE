package org.firstinspires.ftc.teamcode.teamspecific;

import com.qualcomm.robotcore.hardware.configuration.annotations.DeviceProperties;
import com.qualcomm.robotcore.hardware.configuration.annotations.MotorType;
import org.firstinspires.ftc.robotcore.external.navigation.Rotation;

public final class CustomHardware {
    @MotorType(
            ticksPerRev = 28 * 1.0, // 28.0
            gearing = 1.0,
            maxRPM = 6600,
            orientation = Rotation.CW
    )
    @DeviceProperties(
            name = "NeveRest Orbital 1:1",
            xmlTag = "NeveRest_Orbital1"
    )
    public interface AndyMark_NeveRest_Orbital1 {
    }

    @MotorType(
            ticksPerRev = 28 * 3.7, // 103.6
            gearing = 3.7,
            maxRPM = 1784,
            orientation = Rotation.CW
    )
    @DeviceProperties(
            name = "NeveRest Orbital 3.7:1",
            xmlTag = "NeveRest_Orbital3_7"
    )
    public interface AndyMark_NeveRest_Orbital3_7 {
    }

    @MotorType(
            ticksPerRev = 28 * 19.2, // 537.6
            gearing = 19.2,
            maxRPM = 344,
            orientation = Rotation.CW
    )
    @DeviceProperties(
            name = "NeveRest Orbital 19.2:1 (Orbital 20)",
            xmlTag = "NeveRest_Orbital19_2"
    )
    public interface AndyMark_NeveRest_Orbital19_2 {
    }

    @MotorType(
            ticksPerRev = 28 * 50.9, // 1425.2
            gearing = 50.9,
            maxRPM = 130,
            orientation = Rotation.CW
    )
    @DeviceProperties(
            name = "NeveRest Orbital 50.9:1",
            xmlTag = "NeveRest_Orbital50_9"
    )
    public interface AndyMark_NeveRest_Orbital50_9 {
    }

    @MotorType(
            ticksPerRev = 28 * 263.7, // 7383.6
            gearing = 263.7,
            maxRPM = 25,
            orientation = Rotation.CW
    )
    @DeviceProperties(
            name = "NeveRest Orbital 263.7:1",
            xmlTag = "NeveRest_Orbital263_7"
    )
    public interface AndyMark_NeveRest_Orbital263_7 {
    }
}
