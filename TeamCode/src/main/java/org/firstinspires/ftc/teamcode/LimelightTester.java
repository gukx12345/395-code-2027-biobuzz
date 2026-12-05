/*
 * Gamepad 1 controls
 * D-pad left/right selects a configured pipeline slot. LB/RB changes the page.
 * X takes a snapshot. B pauses or resumes polling.
 * D-pad up/down adjusts simulated field yaw. Y sends yaw. A sends Python inputs.
 */
package org.firstinspires.ftc.teamcode;

import java.util.Arrays;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "LimelightTester", group = "Test")
public class LimelightTester extends OpMode {
    private static final String[] PAGES = {"Targets", "Detections", "Pose", "Status / Python"};
    private Limelight3A limelight;
    private int slot;
    private int page;
    private int snapshot;
    private double simulatedFieldYaw;
    private double nextUpdate;
    private String operation = "";

    @Override public void init() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(50);
        telemetry.setMsTransmissionInterval(200);
    }

    @Override public void start() {
        selectPipeline(0);
        limelight.start();
    }

    @Override public void loop() {
        if (gamepad1.dpadRightWasPressed()) selectPipeline((slot + 1) % 10);
        if (gamepad1.dpadLeftWasPressed()) selectPipeline((slot + 9) % 10);
        if (gamepad1.rightBumperWasPressed()) page = (page + 1) % PAGES.length;
        if (gamepad1.leftBumperWasPressed()) page = (page + PAGES.length - 1) % PAGES.length;
        if (gamepad1.dpadUpWasPressed()) simulatedFieldYaw += 5;
        if (gamepad1.dpadDownWasPressed()) simulatedFieldYaw -= 5;
        if (gamepad1.bWasPressed()) {
            if (limelight.isRunning()) {
                limelight.pause();
            } else {
                limelight.start();
            }
        }
        if (gamepad1.xWasPressed()) {
            operation = "Snapshot saved: " + limelight.captureSnapshot(
                    "bench-" + System.currentTimeMillis() + "-" + ++snapshot);
        }
        if (gamepad1.yWasPressed()) {
            operation = "Simulated yaw sent: " + limelight.updateRobotOrientation(simulatedFieldYaw);
        }
        if (gamepad1.aWasPressed()) {
            operation = "Python inputs sent: " + limelight.updatePythonInputs(
                    new double[]{simulatedFieldYaw, slot, page});
        }
        if (time < nextUpdate) {
            return;
        }
        nextUpdate = time + 0.2;

        LLResult result = limelight.getLatestResult();
        telemetry.addData("Page", PAGES[page]);
        telemetry.addData("Connection / polling", "%b / %b", limelight.isConnected(), limelight.isRunning());
        telemetry.addData("Requested slot", slot);
        telemetry.addData("Simulated yaw", "%.0f deg", simulatedFieldYaw);
        telemetry.addData("Last operation", operation);
        if (page == 3) {
            LLStatus status = limelight.getStatus();
            telemetry.addData("Camera", "%.0f FPS / %.1f%% CPU / %.1f C",
                    (double) status.getFps(), status.getCpu(), status.getTemp());
            telemetry.addData("Status pipeline", "%d / %s", status.getPipelineIndex(), status.getPipelineType());
            telemetry.addData("Since update", "%d ms", limelight.getTimeSinceLastUpdate());
        }
        if (result != null) {
            telemetry.addData("Frame", "slot %d / %s / valid %b / %d ms old",
                    result.getPipelineIndex(), result.getPipelineType(), result.isValid(), result.getStaleness());
            telemetry.addData("Capture / targeting / parse ms", "%.1f / %.1f / %.1f",
                    result.getCaptureLatency(), result.getTargetingLatency(), result.getParseLatency());
            if (page == 3) {
                telemetry.addData("Python output", Arrays.toString(result.getPythonOutput()));
            }
            boolean usable = limelight.isConnected() && limelight.isRunning()
                    && result.isValid() && result.getPipelineIndex() == slot
                    && result.getStaleness() >= 0 && result.getStaleness() <= 150;
            if (usable) {
                showResult(result);
            }
        } else {
            telemetry.addLine("Waiting for a frame");
        }
        telemetry.update();
    }

    private void selectPipeline(int requested) {
        slot = requested;
        operation = "Pipeline switch acknowledged: " + limelight.pipelineSwitch(slot);
    }

    private void showResult(LLResult result) {
        switch (page) {
            case 0:
                telemetry.addData("tx / ty / area", "%.2f / %.2f / %.2f",
                        result.getTx(), result.getTy(), result.getTa());
                telemetry.addData("txNC / tyNC / focus", "%.2f / %.2f / %.2f",
                        result.getTxNC(), result.getTyNC(), result.getFocusMetric());
                for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                    telemetry.addData("Tag " + tag.getFiducialId(), "%s / %.2f / %.2f",
                            tag.getFamily(), tag.getTargetXDegrees(), tag.getTargetYDegrees());
                    telemetry.addData("Tag in camera space", tag.getTargetPoseCameraSpace());
                }
                break;
            case 1:
                for (LLResultTypes.ColorResult color : result.getColorResults()) {
                    telemetry.addData("Color", "%.2f / %.2f / area %.2f",
                            color.getTargetXDegrees(), color.getTargetYDegrees(), color.getTargetArea());
                }
                for (LLResultTypes.DetectorResult detection : result.getDetectorResults()) {
                    telemetry.addData("Detector", "%s / confidence %.2f / area %.2f",
                            detection.getClassName(), detection.getConfidence(), detection.getTargetArea());
                }
                for (LLResultTypes.ClassifierResult classification : result.getClassifierResults()) {
                    telemetry.addData("Classifier", "%s / %.2f",
                            classification.getClassName(), classification.getConfidence());
                }
                for (LLResultTypes.BarcodeResult barcode : result.getBarcodeResults()) {
                    telemetry.addData("Barcode", barcode.getData());
                }
                break;
            case 2:
                telemetry.addData("MegaTag / MegaTag2", "%s / %s", result.getBotpose(), result.getBotpose_MT2());
                telemetry.addData("Tags / span / avg distance / area", "%d / %.2f / %.2f / %.2f",
                        result.getBotposeTagCount(), result.getBotposeSpan(),
                        result.getBotposeAvgDist(), result.getBotposeAvgArea());
                telemetry.addData("MT1 deviations", Arrays.toString(result.getStddevMt1()));
                telemetry.addData("MT2 deviations", Arrays.toString(result.getStddevMt2()));
                break;
            default:
                break;
        }
    }

    @Override public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }
}
