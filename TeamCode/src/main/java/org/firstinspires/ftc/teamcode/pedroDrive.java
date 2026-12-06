package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;


import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
@TeleOp(name = "pedro drive", group = "Robot")
public class pedroDrive extends OpMode {

    private ScoringHardware scoring;
    private Follower follower;
    boolean shooterOn = false;
    boolean robotCentric = false;
    boolean autoAim = false;

    private long previousLoopStart;
    private long totalLoopNanos;
    private long worstLoopNanos;
    private int measuredLoops;

    @Override
    public void init() {
        scoring = new ScoringHardware(hardwareMap);
        follower = Constants.create(hardwareMap);

        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();
        telemetry.addData("Starting pose", follower.pose());
        telemetry.update();
    }

    @Override
    public void loop() {
        long loopStart = System.nanoTime();
        if (previousLoopStart != 0) {
            long loopNanos = loopStart - previousLoopStart;
            totalLoopNanos += loopNanos;
            worstLoopNanos = Math.max(worstLoopNanos, loopNanos);
            measuredLoops++;
        }
        previousLoopStart = loopStart;
        boolean reportLoop = totalLoopNanos >= 200_000_000L;

        boolean resetPose = gamepad1.aWasPressed();
        boolean aimPressed = gamepad1.dpadLeftWasPressed();
        if (resetPose || Math.abs(gamepad1.right_stick_x) > 0.1) {
            autoAim = false;
        } else if (aimPressed) {
            autoAim = true;
        }
        if (resetPose) {
            follower.stop();
            follower.setPose(new Pose(8.44632178681658, 133.16362847222223, 0));
            follower.update();
            telemetry.addData("Reset pose", follower.pose());
            telemetry.update();
        } else {
            updateDrive(reportLoop);
        }

        if (gamepad1.y || gamepad2.y) {
            shooterOn = true;
        }

        if (gamepad1.b || gamepad2.b) {
            shooterOn = false;
        }

        scoring.updateTeleOp(
                gamepad1.left_trigger > 0.1 || gamepad2.left_trigger > 0.1,
                shooterOn,
                gamepad1.right_trigger_pressed || gamepad2.right_trigger_pressed,
                gamepad1.x || gamepad2.x,
                gamepad1.b || gamepad2.b,
                getRuntime());

        if (gamepad1.dpad_down || gamepad2.dpad_down) {
            scoring.flowerIntake();
        } else if (gamepad1.dpad_right || gamepad2.dpad_right) {
            scoring.flowerBlock();
        } else if (gamepad1.dpad_up || gamepad2.dpad_up) {
            scoring.flowerUp();
        }

        if (reportLoop) {
            telemetry.addData("Loop avg / worst", "%.1f / %.1f ms",
                    totalLoopNanos / (measuredLoops * 1_000_000.0), worstLoopNanos / 1_000_000.0);
            telemetry.update();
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
            double hiveY = robotPose.y() > 70 ? 90 : 51;
            double dx = 57.75 - robotPose.x();
            double dy = hiveY - robotPose.y();
            // Aim the opposite end of the chassis at the hive.
            hiveAngle = dx == 0 && dy == 0 ? robotPose.heading() : Math.atan2(-dy, -dx);
            powers = ManualDrive.headingLock(follower, Constants.foresightConfig.headingFeedback.get(), powers, hiveAngle,
                    Constants.foresightConfig.headingBrakeCoefficients.get().x(),
                    Constants.foresightConfig.headingBrakeCoefficients.get().y(), 0.5);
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
        }
        if (reportLoop) {
            telemetry.addLine(fieldCentric ? "FIELD centric" : "ROBOT centric");
            telemetry.addLine(gamepad1.right_bumper ? "HALF speed" : "FULL speed");
        }
        follower.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
            follower.update();
        }
        if (scoring != null) {
            scoring.stop();
        }
    }
}
