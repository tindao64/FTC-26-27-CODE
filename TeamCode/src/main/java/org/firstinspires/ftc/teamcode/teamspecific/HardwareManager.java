package org.firstinspires.ftc.teamcode.teamspecific;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Map;
import java.util.Objects;
import java.util.TreeMap;
import java.util.function.Supplier;

public enum HardwareManager {
    INSTANCE;


    @FunctionalInterface
    public interface HardwareFactory {
        Hardware create(HardwareMap hardwareMap);
    }

    private final TreeMap<String, HardwareFactory> hardwareTypes = new TreeMap<>();

    private HardwareFactory selectedHardware = null;

    public boolean hasSelectedHardware() {
        return selectedHardware != null;
    }

    @Autonomous(name="Select Team")
    public static class SelectionOpMode extends LinearOpMode {
        @Override
        public void runOpMode() {
            INSTANCE.selectHardwareGamepad(gamepad1, telemetry, () -> this.opModeInInit() || this.opModeIsActive());
        }
    }

    public void registerHardware(String name, HardwareFactory factory) {
        if (hardwareTypes.containsKey(name)) {
            throw new IllegalStateException("Hardware already registered: " + name);
        }

        hardwareTypes.put(name, factory);
    }

    public void selectHardwareGamepad(Gamepad gamepad, Telemetry telemetry, Supplier<Boolean> isActive) {
        assert !hardwareTypes.isEmpty();
        String entry = hardwareTypes.firstKey();

        while (isActive.get()) {
            // Print menu
            telemetry.clearAll();
            telemetry.addLine("Select a hardware:");
            telemetry.addLine("Use dpad to navigate, right bumper to select");

            for (String e : hardwareTypes.keySet()) {
                boolean selected = Objects.equals(e, entry);

                String line = (selected ? "> " : "  ") + e;
                telemetry.addLine(line);
            }

            telemetry.update();

            // Gamepad selection
            if (gamepad.dpadDownWasPressed()) {
                String next = hardwareTypes.higherKey(entry);
                if (next != null) {
                    entry = next;
                }
            }

            if (gamepad.dpadUpWasPressed()) {
                String prev = hardwareTypes.lowerKey(entry);
                if (prev != null) {
                    entry = prev;
                }
            }

            if (gamepad.rightBumperWasPressed()) {
                assert hardwareTypes.containsKey(entry);
                selectedHardware = hardwareTypes.get(entry);
                break;
            }
        }

        telemetry.clearAll();
    }

    /**
     * Create the hardware. Auto-selects if there is exactly one Hardware
     * registered and nothing is selected
     * @return the hardware
     */
    public Hardware createHardware(HardwareMap hardwareMap) {
        if (!hasSelectedHardware()) {
            if (hardwareTypes.size() == 1) {
                Map.Entry<String, HardwareFactory> firstEntry = hardwareTypes.firstEntry();
                assert firstEntry != null;

                selectedHardware = firstEntry.getValue();
                assert hasSelectedHardware();
            } else {
                throw new IllegalStateException("Hardware not selected!");
            }
        }

        return selectedHardware.create(hardwareMap);
    }
}
