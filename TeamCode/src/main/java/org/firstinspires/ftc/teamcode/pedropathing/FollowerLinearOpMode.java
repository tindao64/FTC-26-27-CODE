package org.firstinspires.ftc.teamcode.pedropathing;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import org.firstinspires.ftc.teamcode.teamspecific.Hardware;
import org.firstinspires.ftc.teamcode.teamspecific.HardwareManager;

public abstract class FollowerLinearOpMode extends BulkReadingLinearOpMode {
    public Follower follower;
    public Hardware hardware;

    /**
     * MUST call this in init()
     */
    protected final void initFollowerOpMode() {
         // Setup telemetry
         telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());

         setupBulkReading();

         hardware = HardwareManager.INSTANCE.createHardware(hardwareMap);

         follower = hardware.getFollower();

         // reset position hack
         follower.setStartingPose(new Pose());
         follower.update();
         follower.setPose(new Pose());
    }

    protected final void updateFollower() {
        updateBulkReadCache();
        follower.update();
        hardware.update();
    }
}

