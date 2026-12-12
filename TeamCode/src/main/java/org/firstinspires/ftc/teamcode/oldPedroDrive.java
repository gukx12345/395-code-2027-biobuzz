package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;


import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
@Disabled
@TeleOp(name = "old pedro drive", group = "Robot")
public class oldPedroDrive extends OpMode {
    private ScoringHardware scoring;
    private Follower follower;
    boolean shooterOn = false;
    boolean robotCentric = false;
    boolean halfSpeed = false;
    boolean autoAim = false;

    @Override
    public void init() {
        scoring = new ScoringHardware(hardwareMap);
        follower = Constants.create(hardwareMap);

        follower.update();
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_left) {
            autoAim = true;
        } else if (gamepad1.right_stick_x != 0) {
            autoAim = false;
        }
        // If you press the A button, then you reset the Yaw to be zero from the way
        // the robot is currently pointing
        if (gamepad1.a) {
            Pose robotPose = follower.pose();
            Pose cornerPose = new Pose(8.44632178681658, 133.16362847222223, 0);

            follower.stop();
            follower.setPose(cornerPose);
            follower.update();

            telemetry.addData("Reset pose", follower.pose());
            telemetry.addData("Follower mode", follower.mode());
            telemetry.update();
        }

        // If you press the left bumper, you get a drive from the point of view of the robot
        // (much like driving an RC vehicle)
        if (gamepad1.leftBumperWasPressed()) {
            robotCentric = !robotCentric;
        }

        //finds angle needed to face the hive
        // x=57.75 y=90 or 51
        Pose robotPose = follower.pose();
        double hiveAngle = 0;
        if (robotPose.y() > 70) {
            //aim for top hive (park zone hive)
            // 57.75, 90
            hiveAngle = Math.atan((90 - robotPose.y()) / (57.75 - robotPose.x()));
            hiveAngle+=Math.toRadians(180);
        } else {
            //aim for bottom hive (garden hive)
            // 57.75 51
            hiveAngle = Math.atan((51 - robotPose.y()) / (57.75 - robotPose.x()));
            hiveAngle+=Math.toRadians(180);
        }


        if (autoAim) {
            // auto sets the heading to face the hive
            DrivePowers powers = ManualDrive.fieldCentric(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, follower.pose().heading());
            powers = ManualDrive.headingLock(follower, Constants.foresightConfig.headingFeedback.get(), powers, hiveAngle,
                    Constants.foresightConfig.headingBrakeCoefficients.get().x(),
                    Constants.foresightConfig.headingBrakeCoefficients.get().y(),1);
            ManualDrive.driveOrHold(follower,powers);
            telemetry.addLine("FIELD centric");
            telemetry.addLine("AUTO AIMING");
        } else {
            if (robotCentric) {
                ManualDrive.driveOrHold(follower, -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
                telemetry.addLine("ROBOT centric");
            } else {
                DrivePowers powers = ManualDrive.fieldCentric(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, follower.pose().heading());
                ManualDrive.driveOrHold(follower, powers);
                telemetry.addLine("FIELD centric");
            }
        }
        follower.update();

        if (gamepad1.y || gamepad2.y) {
            shooterOn = true;
        }

        if (gamepad1.b || gamepad2.b) {
            shooterOn = false;
        }
        // ahh

        if (gamepad1.right_trigger_pressed || gamepad2.right_trigger_pressed) {
            scoring.blockerShoot();
        } else {
            scoring.blockerBlock();
        }

        // Scoring controls
        scoring.update(
                gamepad1.left_trigger_pressed || gamepad2.left_trigger_pressed,
                shooterOn,
                gamepad1.right_trigger_pressed || gamepad2.left_trigger_pressed,
                gamepad1.x || gamepad2.x);

        if (gamepad1.dpad_down || gamepad2.dpad_down) {
            scoring.flowerIntake();
        } else if (gamepad1.dpad_right || gamepad2.dpad_right) {
            scoring.flowerBlock();
        } else if (gamepad1.dpad_up || gamepad2.dpad_up) {
            scoring.flowerUp();
        }

    }
    @Override
    public void stop() {
        if (scoring != null) {
            scoring.stop();
        }
    }
}