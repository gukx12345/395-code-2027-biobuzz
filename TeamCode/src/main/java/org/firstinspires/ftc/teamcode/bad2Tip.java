package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.RobotLog;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@Autonomous(name = "2Tip", group = "Autonomous")
public class bad2Tip extends LinearOpMode {

    public static double flywheelTolerance = 45;
    public static double flywheelTarget = ScoringHardware.SHOOTER_POWER;

    private Follower follower;
    private ScoringHardware scoring;
    private GoBildaPinpointDriver pinpoint;
    private boolean reachedPark;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    static final Pose START_POSE = PoseFactory.degrees().of(54.3429, 7.9925, 270); //59.3429 before
    private final Pose prepareToCollectSpike = poseFactory.of(23.0187, 6.0, 180); //original y is 7.8559
    private final Pose prepareToCollectSpikeControl1 = poseFactory.of(41.5677, 23.069, 0);
    private final Pose prepareToCollectSpikeSegment1Start = poseFactory.of(23.0187, 6.0, 270); // original y is 7.8559
    private final Pose prepareToCollectSpikeSegment1End = poseFactory.of(23.0187, 6.0, 270);// original y is 7.8559
    private final Pose prepareToCollectSpikeSegment2Start = poseFactory.of(23.0187, 6.0, 270);// original y is 7.8559
    private final Pose prepareToCollectSpikeSegment2End = poseFactory.of(23.0187, 6.0, 180);// original y is 7.8559
    private final Pose prepareToCollectSpikeSegment3Start = poseFactory.of(23.0187, 6.0, 180);// original y is 7.8559
    private final Pose prepareToCollectSpikeSegment3End = poseFactory.of(23.0187, 6.0, 180);// original y is 7.8559
    private final Pose collectSpike = poseFactory.of(7.0, 6.0, 179.984);
    private final Pose driveToShoot2 = poseFactory.of(59.3266, 125, 90); // original is 131.7803
    private final Pose driveToShoot2Control1 = poseFactory.of(32.8374, 70.0747, 0);
    private final Pose driveToShoot2Control2 = poseFactory.of(26.0346, 130.6601, 0);
    private final Pose driveToShoot2Control3 = poseFactory.of(62.5664, 108.83, 0);
    private final Pose driveToShoot2Segment1Start = poseFactory.of(59.3266, 125, 180);
    private final Pose driveToShoot2Segment1End = poseFactory.of(59.3266, 125, 180);
    private final Pose driveToShoot2Segment2Start = poseFactory.of(59.3266, 125, 180);
    private final Pose driveToShoot2Segment2End = poseFactory.of(59.3266, 125, 90);
    private final Pose prepareToFlowerIntake = poseFactory.of(46.7148, 114.7991, 90);
    private final Pose prepareToFlowerIntakeControl1 = poseFactory.of(63.7557, 112.0825, 0);
    private final Pose collectFlower = poseFactory.of(46.71, 122.0197, 90.0267); // original 125.0197 y
    private final Pose outFromFlower = poseFactory.of(46.71, 114.8, 90);
    private final Pose driveToShoot2FromFlower = poseFactory.of(59.33, 125, 90); // original 131.78
    private final Pose driveToShoot2FromFlowerControl1 = poseFactory.of(64.0898, 112.233, 0);
    private final Pose park = poseFactory.of(8, 88.6427, 0); // original 13.0804
    private final Pose parkControl1 = poseFactory.of(65.2451, 108.3786, 0);
    private final Pose parkControl2 = poseFactory.of(21.7418, 130.6269, 0);
    private final Pose parkControl3 = poseFactory.of(33.7381, 69.1183, 0);
    private final Pose parkSegment1Heading = poseFactory.of(8, 88.6427, 90);
    private final Pose parkSegment2Start = poseFactory.of(8, 88.6427, 90);
    private final Pose parkSegment2End = poseFactory.of(8, 88.6427, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                scoring.spinUpOnlyCommand,
                scoring.waitForFlywheel(flywheelTolerance, 2.0),
                scoring.alreadyOnFlywheelShootSequenceKeepOn(),
                waitMs(500),
                scoring.spinUpOnlyCommand,
                follow(follower, prepareToCollectSpike()),
                waitMs(1000),
                scoring.intakeAndFlywheelCommand,
                follow(follower, collectSpike()).raceWith(waitMs(4000)),
                waitMs(1500),
                scoring.spinUpOnlyCommand,
                follow(follower, driveToShoot2()),
                scoring.waitForFlywheel(flywheelTolerance, 0.5),
                scoring.alreadyOnFlywheelShootSequenceKeepOn(),
                follow(follower, prepareToFlowerIntake()),
                scoring.flowerIntakeCommand,
                waitMs(1500),
                scoring.intakeAndFlywheelCommand,
                follow(follower, collectFlower()),
                waitMs(2000),
                follow(follower, outFromFlower()),
                scoring.flowerUpCommand,
                waitMs(500),
                scoring.spinUpOnlyCommand,
                follow(follower, driveToShoot2FromFlower()),
                waitMs(500),
                scoring.waitForFlywheel(flywheelTolerance, 0.5),
                scoring.alreadyOnFlywheelShootSequenceKeepOn(),
                follow(follower, park()),
                instant(() -> {
                    Pose pose = follower.pose();
                    reachedPark = hasValidPose(pose)
                            && Math.hypot(pose.x() - park.x(), pose.y() - park.y())
                            <= Constants.foresightConfig.translationalConstraint.get()
                            && Math.abs(Angle.normalizeSigned(pose.heading() - park.heading()))
                            <= Constants.foresightConfig.headingConstraint.get();
                })
        );
    }

    @Override
    public void runOpMode() {
        OpModeStorage.autonomousEndPose = null;
        reachedPark = false;
        Scheduler.reset();
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);
        follower.update();

        double target = Double.isFinite(flywheelTarget) && flywheelTarget > 0
                ? flywheelTarget : ScoringHardware.SHOOTER_POWER;
        scoring = new ScoringHardware(hardwareMap, target);

        scoring.flowerUp();
        scoring.blockerBlock();
//        scoring.centerTurret();

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        schedule(autoRoutine());
        double lastTelemetry = getRuntime();
        int loops = 0;
        try {
            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();

                double now = getRuntime();
                loops++;
                if (now - lastTelemetry >= 0.2) {
                    telemetry.addData("Pose", follower.pose());
                    telemetry.addData("Avg loop", "%.1f ms", (now - lastTelemetry) * 1000 / loops);
                    telemetry.update();
                    lastTelemetry = now;
                    loops = 0;
                }
            }
        } finally {
            Pose finalPose = follower.pose();
            if (hasValidPose(finalPose)) {
                OpModeStorage.autonomousEndPose = new OpModeStorage.SavedPose(finalPose, false);
                RobotLog.ii("PoseHandoff", "2Tip saved measured pose: %s", finalPose);
            } else if (reachedPark) {
                OpModeStorage.autonomousEndPose = new OpModeStorage.SavedPose(park, true);
                RobotLog.ii("PoseHandoff", "2Tip saved park fallback: %s", park);
            } else {
                RobotLog.ii("PoseHandoff", "2Tip rejected pose %s; Pinpoint %s; park confirmed %b",
                        finalPose, pinpoint.getDeviceStatus(), reachedPark);
            }
        }
    }

    private boolean hasValidPose(Pose pose) {
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(pose.x())
                && Double.isFinite(pose.y())
                && Double.isFinite(pose.heading());
    }

    public Path prepareToCollectSpike() {
        return Paths.curve(START_POSE, prepareToCollectSpikeControl1, prepareToCollectSpike).heading(Interpolator.piecewise().until(0.2, Interpolator.linear(prepareToCollectSpikeSegment1Start, prepareToCollectSpikeSegment1End)).until(0.6, Interpolator.linear(prepareToCollectSpikeSegment2Start, prepareToCollectSpikeSegment2End)).until(1, Interpolator.linear(prepareToCollectSpikeSegment3Start, prepareToCollectSpikeSegment3End)));
    }

    public Path collectSpike() {
        return Paths.line(prepareToCollectSpike, collectSpike).tangent().with(Constants.foresightConfig.maxPathSpeed.at(0.3));
    }
    public Path reverseCollectSpike(){
        return Paths.line(collectSpike,prepareToCollectSpike).reverseTangent().with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }

    public Path driveToShoot2() {
        return Paths.curve(collectSpike, driveToShoot2Control1, driveToShoot2Control2, driveToShoot2Control3, driveToShoot2).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(driveToShoot2Segment1Start, driveToShoot2Segment1End)).until(1, Interpolator.linear(driveToShoot2Segment2Start, driveToShoot2Segment2End)));
    }

    public Path prepareToFlowerIntake() {
        return Paths.curve(driveToShoot2, prepareToFlowerIntakeControl1, prepareToFlowerIntake).constant(prepareToFlowerIntake);
    }

    public Path collectFlower() {
        return Paths.line(prepareToFlowerIntake, collectFlower).tangent().with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }

    public Path outFromFlower() {
        return Paths.line(collectFlower, outFromFlower).reverseTangent();
    }

    public Path driveToShoot2FromFlower() {
        return Paths.curve(outFromFlower, driveToShoot2FromFlowerControl1, driveToShoot2FromFlower).constant(driveToShoot2FromFlower);
    }

    public Path park() {
        return Paths.curve(driveToShoot2FromFlower, parkControl1, parkControl2, parkControl3, park).heading(Interpolator.piecewise().until(0.5, Interpolator.constant(parkSegment1Heading)).until(1, Interpolator.linear(parkSegment2Start, parkSegment2End)));
    }
}
