package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

//@Autonomous(name = "Limelight Test", group = "Diagnostics")
public class LimelightTest extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        telemetry.setMsTransmissionInterval(100);
        limelight.setPollRateHz(50);
        limelight.pipelineSwitch(0);
        limelight.start();
        try {
            while (!isStopRequested()) {
                telemetry.addData("Mode", isStarted() ? "RUNNING" : "INIT - live test");
                telemetry.addData("Camera connected", limelight.isConnected());
                LLResult result = limelight.getLatestResult();
                if (result != null && result.isValid() && result.getStaleness() < 250) {
                    telemetry.addData("TX (deg)", "%.2f", result.getTx());
                    telemetry.addData("TY (deg)", "%.2f", result.getTy());
                    telemetry.addData("Target area (%%)", "%.3f", result.getTa());
                    telemetry.addData("Capture latency (ms)", result.getCaptureLatency());
                    telemetry.addData("Targeting latency (ms)", result.getTargetingLatency());
                    telemetry.addData("Result age (ms)", result.getStaleness());
                    telemetry.addData("Camera centered", Math.abs(result.getTx()) <= 1.5 ? "YES" : "NO");
                    telemetry.addData("Tags detected", result.getFiducialResults().size());
                    for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                        int id = tag.getFiducialId();
                        telemetry.addData("Tag " + id, "TX %.2f deg, TY %.2f deg", tag.getTargetXDegrees(), tag.getTargetYDegrees());
                        Pose3D pose = tag.getTargetPoseCameraSpace();
                        if (pose != null) {
                            Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
                            double distance = Math.sqrt(p.x*p.x + p.y*p.y + p.z*p.z);
                            telemetry.addData("Tag " + id + " range (in)", "%.2f", distance);
                        }
                    }
                } else {
                    telemetry.addLine("No fresh valid target. Point camera at an AprilTag.");
                }
                telemetry.update();
                sleep(50);
            }
        } finally {
            limelight.stop();
        }
    }
}
