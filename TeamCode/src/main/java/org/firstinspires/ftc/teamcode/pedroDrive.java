package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import java.util.ArrayList;
import java.util.List;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
@Config
@TeleOp(name = "pedro drive", group = "Robot")
public class pedroDrive extends OpMode {
//gu
    private ScoringHardware scoring;
    private Follower follower;
    private String poseSource;
    private Pose startingPose;
    boolean robotCentric = false;
    boolean autoAim = false;

    public static boolean autoBulkReads = true;
    public static double leadTimeSeconds = 0.5;
    public static double farShooterTicksPerSecond = 1080;
    public static double farRangeBandInches = 6;
    private static final double HIVE_X = 57.75;
    private static final double NEAR_SIDE_HIVE_Y = 51;
    private static final double NEAR_RANGE_INCHES = Math.hypot(
            HIVE_X - bad2Tip.START_POSE.x(), NEAR_SIDE_HIVE_Y - bad2Tip.START_POSE.y());
    private static final double FAR_RANGE_INCHES = Math.hypot(HIVE_X - 10, NEAR_SIDE_HIVE_Y - 10);
    private static final double TURRET_OFFSET_RATE_RAD_PER_SEC = 3;
    private double turretOffsetRadians;
    private double aimShooterTarget;

    private GoBildaPinpointDriver pinpoint;

    private List<LynxModule> hubs;
    private final List<LynxModule.BulkCachingMode> previousBulkModes = new ArrayList<>();
    private long totalDriveNanos;
    private long totalScoringNanos;
    private int timedSections;
    private long previousLoopStart;
    private long totalLoopNanos;
    private long worstLoopNanos;
    private int measuredLoops;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        if (autoBulkReads) {
            hubs = hardwareMap.getAll(LynxModule.class);
            for (LynxModule hub : hubs) {
                previousBulkModes.add(hub.getBulkCachingMode());
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }
        }
        scoring = new ScoringHardware(hardwareMap);
        follower = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());

        OpModeStorage.SavedPose savedPose = OpModeStorage.autonomousEndPose;
        if (savedPose != null) {
            follower.setPose(savedPose.pose);
        }
        follower.update();
        startingPose = follower.pose();
        if (savedPose == null) {
            poseSource = "no auto pose";
        } else {
            poseSource = savedPose.parkFallback ? "park fallback" : "measured auto pose";
        }
        RobotLog.ii("PoseHandoff", "Pedro %s: %s; read back: %s",
                poseSource, savedPose == null ? null : savedPose.pose, startingPose);
        init_loop();
    }

    @Override
    public void init_loop() {
        addPoseTelemetry("Pose (" + poseSource + ")", startingPose);
        telemetry.update();
    }

    private void addPoseTelemetry(String label, Pose pose) {
        telemetry.addData(label, "X %.2f in | Y %.2f in | heading %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    @Override
    public void loop() {
        long loopStart = System.nanoTime();
        long loopNanos = previousLoopStart == 0 ? 0 : loopStart - previousLoopStart;
        if (previousLoopStart != 0) {
            totalLoopNanos += loopNanos;
            worstLoopNanos = Math.max(worstLoopNanos, loopNanos);
            measuredLoops++;
        }
        previousLoopStart = loopStart;
        boolean reportLoop = totalLoopNanos >= 200_000_000L;

        boolean resetPose = gamepad1.aWasPressed();
        boolean aimPressed = gamepad1.dpadLeftWasPressed();
        if (resetPose) {
            autoAim = false;
        } else if (aimPressed) {
            autoAim = !autoAim;
        }

//        double offsetInput = gamepad2.right_stick_x;
//        if (Math.abs(offsetInput) > 0.05) {
//            double seconds = Math.min(loopNanos / 1_000_000_000.0, 0.1);
//            turretOffsetRadians += offsetInput * TURRET_OFFSET_RATE_RAD_PER_SEC * seconds;
//        }

        aimShooterTarget = ScoringHardware.SHOOTER_POWER;
        if (resetPose) {
            follower.stop();
            follower.setPose(new Pose(8.44632178681658, 133.16362847222223, 0));
            follower.update();
        } else {
            updateDrive(reportLoop);
        }

        long scoringStart = System.nanoTime();
        scoring.updateTeleOp(gamepad1, gamepad2, getRuntime(), aimShooterTarget);
        totalDriveNanos += scoringStart - loopStart;
        totalScoringNanos += System.nanoTime() - scoringStart;
        timedSections++;

        if (reportLoop) {
            addPoseTelemetry("Pose", follower.pose());
            double targetVelocity = scoring.getCommandedShooterVelocity();
            double currentVelocity = scoring.getMeasuredShooterVelocity();
            telemetry.addData("target velocity", targetVelocity);
            telemetry.addData("current velocity", currentVelocity);
            telemetry.addData("error", targetVelocity - currentVelocity);
            telemetry.addData("autoaim offset", "%+.1f deg", Math.toDegrees(turretOffsetRadians));
//            telemetry.addData("Loop avg / worst", "%.1f / %.1f ms",
//                    totalLoopNanos / (measuredLoops * 1_000_000.0), worstLoopNanos / 1_000_000.0);
//            telemetry.addData("Drive / scoring avg", "%.2f / %.2f ms",
//                    totalDriveNanos / (timedSections * 1_000_000.0),
//                    totalScoringNanos / (timedSections * 1_000_000.0));
            telemetry.update();
            totalDriveNanos = 0;
            totalScoringNanos = 0;
            timedSections = 0;
            totalLoopNanos = 0;
            worstLoopNanos = 0;
            measuredLoops = 0;
        }
    }

    private void updateDrive(boolean reportLoop) {
        // If you press the left bumper, you get a drive from the point of view of the robot
        // (much like driving an RC vehicle)
        if (gamepad1.leftBumperWasPressed()) {
            robotCentric = !robotCentric;
        }

        Pose robotPose = follower.pose();
        double speed = gamepad1.right_bumper ? 0.5 : 1.0;
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
        boolean fieldCentric = autoAim || !robotCentric;
        DrivePowers powers = fieldCentric
                ? ManualDrive.fieldCentric(forward, strafe, turn, robotPose.heading())
                : new DrivePowers(forward, strafe, turn);
        double hiveAngle = 0;
        if (autoAim) {
            double hiveY = robotPose.y() > 70 ? 90 : NEAR_SIDE_HIVE_Y;
            double dx = HIVE_X - robotPose.x();
            double dy = hiveY - robotPose.y();
            double range = Math.hypot(dx, dy);
            if (pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
                Velocity velocity = follower.velocity();
                if (Double.isFinite(velocity.vx) && Double.isFinite(velocity.vy)) {
                    double lead = Double.isFinite(leadTimeSeconds) ? Math.max(0, leadTimeSeconds) : 0;
                    dx -= velocity.vx * lead;
                    dy -= velocity.vy * lead;
                }
                if (range > NEAR_RANGE_INCHES
                        && range <= FAR_RANGE_INCHES + Math.max(0, farRangeBandInches)
                        && Double.isFinite(farShooterTicksPerSecond) && farShooterTicksPerSecond > 0) {
                    double fraction = Math.min(1, (range - NEAR_RANGE_INCHES)
                            / (FAR_RANGE_INCHES - NEAR_RANGE_INCHES));
                    aimShooterTarget += fraction * (farShooterTicksPerSecond - aimShooterTarget);
                }
            }
            if (reportLoop) {
                telemetry.addData("Range / shooter target", "%.1f in / %.0f ticks/s", range, aimShooterTarget);
            }
            // Aim the opposite end of the chassis at the hive.
            hiveAngle = dx == 0 && dy == 0 ? robotPose.heading() : Math.atan2(-dy, -dx);
//            powers = ManualDrive.headingLock(follower, Constants.foresightConfig.headingFeedback.get(), powers, hiveAngle,
//                    Constants.foresightConfig.headingBrakeCoefficients.get().x(),
//                    Constants.foresightConfig.headingBrakeCoefficients.get().y(), 1);
            hiveAngle -= turretOffsetRadians;
            scoring.autoAimTurret(robotPose.x(), robotPose.y(), robotPose.heading(), hiveAngle);
        }
        DrivePowers scaled = new DrivePowers(
                powers.forward() * speed, powers.strafe() * speed, powers.turn() * speed);
        if (autoAim) {
            follower.manual(scaled);
            if (reportLoop) {
                telemetry.addData("Aim target / heading", "%.1f / %.1f deg",
                        Math.toDegrees(hiveAngle), Math.toDegrees(robotPose.heading()));
                telemetry.addData("Aim turn", "%.3f", scaled.turn());
                telemetry.addLine("AUTO AIMING");
            }
        } else {
            // Scale the input threshold with power so half speed preserves the stick deadband.
            ManualDrive.driveOrHold(follower, scaled, 0.1 * speed, 0.2);
            scoring.autoAimTurret(0, 0, 0, -turretOffsetRadians);
        }
        if (reportLoop) {
            telemetry.addLine(fieldCentric ? "FIELD centric" : "ROBOT centric");
            telemetry.addLine(gamepad1.right_bumper ? "HALF speed" : "FULL speed");
        }
        follower.update();
    }

    @Override
    public void stop() {
        if (hubs != null) {
            for (int i = 0; i < previousBulkModes.size(); i++) {
                hubs.get(i).setBulkCachingMode(previousBulkModes.get(i));
            }
        }
        if (follower != null) {
            follower.stop();
            follower.update();
        }
        if (scoring != null) {
            scoring.stop();
        }
    }
}
