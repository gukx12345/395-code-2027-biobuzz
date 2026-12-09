package org.firstinspires.ftc.teamcode;
//Make sure this matches your file location

import com.pedropathing.math.Pose;

public class OpModeStorage {
    static SavedPose autonomousEndPose;

    static final class SavedPose {
        final Pose pose;
        final boolean parkFallback;

        SavedPose(Pose pose, boolean parkFallback) {
            this.pose = pose;
            this.parkFallback = parkFallback;
        }
    }
}
