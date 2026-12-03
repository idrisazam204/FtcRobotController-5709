package org.firstinspires.ftc.teamcode.team5709.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/** Shows AprilTags seen by "Webcam 1". */
@TeleOp(name = "Webcam AprilTag Test", group = "5709/Tests")
public class WebcamAprilTagTest extends LinearOpMode {
    private static final double CENTERED_DEGREES = 5.0;

    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    private void initialize() {
        aprilTag = AprilTagProcessor.easyCreateWithDefaults();
        visionPortal = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, "Webcam 1"), aprilTag);
    }

    private void showDetections() {
        List<AprilTagDetection> detections = aprilTag.getDetections();
        telemetry.addData("Camera", visionPortal.getCameraState());
        telemetry.addData("Tags seen", detections.size());

        for (AprilTagDetection detection : detections) {
            if (detection.metadata == null) {
                telemetry.addLine(String.format("\nTag ID %d (unknown tag, no distance)", detection.id));
                continue;
            }

            String direction;
            if (detection.ftcPose.bearing > CENTERED_DEGREES) {
                direction = "LEFT";
            } else if (detection.ftcPose.bearing < -CENTERED_DEGREES) {
                direction = "RIGHT";
            } else {
                direction = "CENTERED";
            }

            telemetry.addLine(String.format("\nTag ID %d - %s", detection.id, detection.metadata.name));
            telemetry.addLine(String.format("Distance: %.1f inches", detection.ftcPose.range));
            telemetry.addLine(String.format("Direction: %s (%.1f deg)", direction, detection.ftcPose.bearing));
            telemetry.addLine(String.format("Tag turned: %.1f deg", detection.ftcPose.yaw));
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initialize();

        telemetry.addData("Camera preview", "Driver Station menu (3 dots) -> Camera Stream");
        telemetry.addData("Status", "Ready - press Start");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            showDetections();
            telemetry.update();

            if (gamepad1.dpad_down) {
                visionPortal.stopStreaming();
            } else if (gamepad1.dpad_up) {
                visionPortal.resumeStreaming();
            }

            sleep(20);
        }

        visionPortal.close();
    }

}
