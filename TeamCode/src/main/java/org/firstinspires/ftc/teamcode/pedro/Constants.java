package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Compatibility shim: the autonomous configuration now lives inside AutoPath. */
public final class Constants {
    private Constants() { }
    public static Follower create(HardwareMap map) {
        return AutoPath.createFollower(map);
    }
}