/*
 * Gamepad 1 controls
 * Hold A to run. Release A or press B to stop.
 * While stopped, X switches between 800 and 1080 ticks/s.
 * D-pad left/right selects a gain. Up/down adjusts it while stopped.
 */
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "ShooterTester", group = "Test")
public class ShooterTester extends OpMode {
    private static final String[] TERMS = {"P", "I", "D"};
    private static final double[] STEPS = {10, 1, 1};
    private final double[] gains = {500, 0, 0};
    private DcMotorEx shooter;
    private int term;
    private int target = 800;

    @Override public void init() {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setPower(0);
        shooter.setDirection(DcMotor.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        applyGains();
        telemetry.setMsTransmissionInterval(150);
    }

    @Override public void loop() {
        boolean run = gamepad1.a && !gamepad1.b;
        boolean toggleTarget = gamepad1.xWasPressed();
        boolean right = gamepad1.dpadRightWasPressed();
        boolean left = gamepad1.dpadLeftWasPressed();
        boolean up = gamepad1.dpadUpWasPressed();
        boolean down = gamepad1.dpadDownWasPressed();
        if (!run) {
            if (toggleTarget) {
                target = target == 800 ? 1080 : 800;
            }
            if (right) {
                term = (term + 1) % TERMS.length;
            } else if (left) {
                term = (term + TERMS.length - 1) % TERMS.length;
            }
            if (up || down) {
                gains[term] = Math.max(0, gains[term] + (up ? STEPS[term] : -STEPS[term]));
                applyGains();
            }
        }

        double commanded = run ? target : 0;
        shooter.setVelocity(commanded);
        double measured = shooter.getVelocity();
        telemetry.addData("Preset / command", "%d / %.0f ticks/s", target, commanded);
        telemetry.addData("Measured / error", "%.0f / %.0f ticks/s", measured, commanded - measured);
        telemetry.addData("Selected", TERMS[term]);
        telemetry.addData("Gains", "P %.0f I %.0f D %.0f F 0", gains[0], gains[1], gains[2]);
        telemetry.update();
    }

    private void applyGains() {
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(gains[0], gains[1], gains[2], 0));
    }

    @Override public void stop() {
        if (shooter != null) {
            shooter.setVelocity(0);
        }
    }
}
