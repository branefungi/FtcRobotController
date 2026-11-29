package org.firstinspires.ftc.robotcontroller.external.samples;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

@TeleOp(name = "Concept: AprilTag Easy", group = "Concept")
public class ConceptAprilTagEasy extends LinearOpMode {

    private static final boolean USE_WEBCAM = true;  // true for webcam, false for phone camera

    /**
     * The variable to store our instance of the AprilTag processor.
     */
    private AprilTagProcessor aprilTag;

    /**
     * The variable to store our instance of the vision portal.
     */

    private VisionPortal visionPortal;

    private DcMotorEx FL; //Front left motor of drivetrain
    private DcMotorEx FR; //Front right motor of drivetrain
    private DcMotorEx BL; //Back left motor of drivetrain
    private DcMotorEx BR; //Back right motor of drivetrain
    private double dampSpeedRatio = 1;
    private double dampTurnRatio  = -0.6;

    @Override
    public void runOpMode() {

        FL = hardwareMap.get(DcMotorEx.class, "left_front_drive");
        FR = hardwareMap.get(DcMotorEx.class, "right_front_drive");
        BL = hardwareMap.get(DcMotorEx.class, "left_back_drive");
        BR = hardwareMap.get(DcMotorEx.class, "right_back_drive");

        // Set motor direction based on which side of the robot the motors are on
        FR.setDirection(DcMotorEx.Direction.FORWARD);
        BR.setDirection(DcMotorEx.Direction.FORWARD);
        FL.setDirection(DcMotorEx.Direction.REVERSE);
        BL.setDirection(DcMotorEx.Direction.REVERSE);

        // See ConceptAprilTag.java for how to add a camera compatibility quirk
        initAprilTag();

        // Wait for the DS start button to be touched.
        telemetry.addData("DS preview on/off", "3 dots, Camera Stream");
        telemetry.addData(">", "Touch START to start OpMode");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {

            telemetryAprilTag();

            // Push telemetry to the Driver Station.
            telemetry.update();

            // Save CPU resources; can resume streaming when needed.
            if (gamepad1.dpad_down) {
                visionPortal.stopStreaming();
            } else if (gamepad1.dpad_up) {
                visionPortal.resumeStreaming();
            }
            // Share the CPU.
            double y = Range.clip(-gamepad1.left_stick_y, -1, 1);
            double x = Range.clip(-gamepad1.left_stick_x, -1, 1);
            double r = Range.clip(-gamepad1.right_stick_x, -1, 1);

            double PowerFL = 0;
            double PowerFR = 0;
            double PowerBL = 0;
            double PowerBR = 0;


            PowerFL = (y - x) * dampSpeedRatio + dampTurnRatio * r;
            PowerFR = (y + x) * dampSpeedRatio - dampTurnRatio * r;
            PowerBL = (y + x) * dampSpeedRatio + dampTurnRatio * r;
            PowerBR = (y - x) * dampSpeedRatio - dampTurnRatio * r;

            double maxFront = Math.max(PowerFL, PowerFR);
            double maxBack = Math.max(PowerBL, PowerBR);
            double maxPower = Math.max(maxFront, maxBack);

            if (maxPower > 1.0) {
                PowerFL /= maxPower;
                PowerFR /= maxPower;
                PowerBL /= maxPower;
                PowerBR /= maxPower;
            }
            //finally moving the motors
            FL.setPower(PowerFL);
            BL.setPower(PowerBL);
            FR.setPower(PowerFR);
            BR.setPower(PowerBR);
        }

        // Save more CPU resources when camera is no longer needed.
        visionPortal.close();

    }   // end method runOpMode()

    /**
     * Initialize the AprilTag processor.
     */
    private void initAprilTag() {

        // Create the AprilTag processor the easy way.
        aprilTag = AprilTagProcessor.easyCreateWithDefaults();

        // Create the vision portal the easy way.
        if (USE_WEBCAM) {
            visionPortal = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, "Webcam 1"), aprilTag);
        } else {
            visionPortal = VisionPortal.easyCreateWithDefaults(
                BuiltinCameraDirection.BACK, aprilTag);
        }

    }   // end method initAprilTag()

    /**
     * Add telemetry about AprilTag detections.
     */
    private void telemetryAprilTag() {

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        telemetry.addData("# AprilTags Detected", currentDetections.size());

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;

                if (singleDet.metadata != null) {
                    telemetry.addLine(String.format("\n==== (ID %d) %s", singleDet.id, singleDet.metadata.name));
                    telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                    telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                    telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
                } else {
                    telemetry.addLine(String.format("\n==== (ID %d) Unknown", singleDet.id));
                    telemetry.addLine(String.format("Center %6.0f %6.0f   (pixels)", singleDet.center.x, singleDet.center.y));
                }
            } else {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                telemetry.addLine(String.format("\n==== Tag Cluster (%s)", clusterDet.metadata.name));
                telemetry.addLine(String.format("Percent tags found: %d", clusterDet.percentClusterFound));
                telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
            }
            rotateDirection(detection);
        }   // end for() loop

        // Add "key" information to telemetry
        telemetry.addLine("\nkey:\nXYZ = X (Right), Y (Forward), Z (Up) dist.");
        telemetry.addLine("PRY = Pitch, Roll & Yaw (XYZ Rotation)");
        telemetry.addLine("RBE = Range, Bearing & Elevation");
        }
            //added method that detects the bearing value and returns an r(rotational) value based on the bearing value
            private double rotateDirection (AprilTagDetection detection) {
                double r = Range.clip(-gamepad1.right_stick_x, -1, 1);
                if (detection.ftcPose != null && detection.ftcPose.bearing < 20 && detection.ftcPose.bearing > 0)
                {
                    return r =-0.5;
                }
                else if (detection.ftcPose != null && detection.ftcPose.bearing < 0 && detection.ftcPose.bearing > - 20) {
                    return r = 0.5;
                }
                else {
                    return r = 0;
                }
        }
}

           // end method telemetryAprilTag()

// end class
