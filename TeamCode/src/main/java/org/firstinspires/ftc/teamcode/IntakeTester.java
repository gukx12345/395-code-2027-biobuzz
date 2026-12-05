// RB for forward or LB for reverse
// X new trial.

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "IntakeTester", group = "Test")
public class IntakeTester extends OpMode {
    private DcMotorEx intake;
    private VoltageSensor battery;
    private long started;
    private double nextSample;
    private int trial;

    @Override public void init() {
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setPower(0);
        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            battery = sensor;
            break;
        }
        telemetry.setMsTransmissionInterval(200);
    }

    @Override public void start() {
        started = System.nanoTime();
        RobotLog.ii("IntakeCurrent", "seconds,trial,power,amps,ticks_per_second,volts");
    }

    @Override public void loop() {
        double power = 0;
        if (gamepad1.left_bumper) {
            power = -0.5;
        } else if (gamepad1.right_bumper) {
            power = 0.8;
        }
        intake.setPower(power);
        if (gamepad1.xWasPressed()) {
            trial++;
        }
        double now = (System.nanoTime() - started) * 1e-9;
        if (now < nextSample) {
            return;
        }
        nextSample = now + 0.025;
        double amps = intake.getCurrent(CurrentUnit.AMPS);
        double velocity = intake.getVelocity();
        double volts = battery == null ? Double.NaN : battery.getVoltage();
        RobotLog.ii("IntakeCurrent", "%.3f,%d,%.2f,%.3f,%.1f,%.2f",
                now, trial, power, amps, velocity, volts);
        telemetry.addData("Trial / power", "%d / %.2f", trial, power);
        telemetry.addData("Current", "%.3f A", amps);
        telemetry.addData("Encoder", "%.1f ticks/s", velocity);
        telemetry.addData("Battery", "%.2f V", volts);
        telemetry.update();
    }

    @Override public void stop() {
        if (intake != null) {
            intake.setPower(0);
        }
    }
}
