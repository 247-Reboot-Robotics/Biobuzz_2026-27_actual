package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraCompatibilityManager;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.Locale;

@TeleOp
public class japrilTeleOp_red extends LinearOpMode {

    // Driving motor speed variables
    double FL;
    double FR;
    double BL;
    double BR;

    // Joystick analog value variables.
    // The "X" refers to the x-axis movement of the joystick.  "Y" follow the same logic.
    // The "Left" or "Right" refers to whether is it the left or right joystick.
    double XLeft;
    double YLeft;
    double XRight;

    ///all comments that are green should be green because they are green

    @Override
    public void runOpMode() throws InterruptedException {

        //if something is going wrong check here first cause normal programmer didn't code this
        // I don't know what I'm doing and I want and explanation once I'm done
        telemetry.addData("Status", "Initialized ");
        telemetry.update();

        // Initializes the motors
        // In other words, it assigns the actual motors to the motor objects
        // Driving motor objects
        // The names refer to the location of the motor, and which wheel it controls
        DcMotor frontLeft = hardwareMap.dcMotor.get("frontLeft");
        DcMotor frontRight = hardwareMap.dcMotor.get("frontRight");
        DcMotor backLeft = hardwareMap.dcMotor.get("backLeft");
        DcMotor backRight = hardwareMap.dcMotor.get("backRight");

        // Assigns directions to the motors so that they all spin the same direction
        /* the directions that the motors should go as long as the encoders aren't broken
        if they are the front right goes into reverse too
        frontLeft: forward
        frontRight: reverse
        backLeft: reverse
        backRight: forward
         */
        frontLeft.setDirection(DcMotor.Direction.FORWARD);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        CameraCompatibilityManager
                .getInstance()
                .addQuirk(0x046d, 0x0825, CameraCompatibilityManager.Quirk.AVOID_LIB_USB_RESET_DEVICE);

        // This has something to do with initializing the april tag pipeline
        AprilTagProcessor april = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .setLensIntrinsics(1399.68, 1399.68, 678.647, 334.736)
                .build();

        VisionPortal vision = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(1280, 720))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(april)
                .enableLiveView(true)
                .build();

        // Makes sure the robot doesn't move after initialized, so we don't get penalized
        waitForStart();

        while (opModeIsActive()) {

            // Reset the motor speed variables to 0
            // This is in the event that one isn't set to 0, so we don't get penalized
            // This also resets the motor speeds if there are no inputs
            FL = 0.0;
            FR = 0.0;
            BL = 0.0;
            BR = 0.0;

            // This inputs the joystick analog values to the joystick variables.
            // YRight is not used at the moment.
	    // XRight is multiplied by 0.65 so that turning is more accurate
            XLeft = gamepad1.left_stick_x;
            YLeft = gamepad1.left_stick_y;
            XRight = gamepad1.right_stick_x * 0.65;

            if (gamepad1.right_trigger >= 0.1) {

                XLeft /= 5;
                YLeft /= 5;
                XRight /= 5;
            }

            List<AprilTagDetection> ATDs = april.getDetections();
            telemetry.addData("# AprilTags Detected", ATDs.size());

            // Step through the list of detections and display info for each one.
            for (AprilTagDetection detection : ATDs) {

                if (detection instanceof AprilTagSingleDetection) {

                    AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;

                    if (singleDet.metadata != null) {

                        telemetry.addLine(String.format(
			    Locale.US,
			    "\n==== (ID %d) %s",
			    singleDet.id,
			    singleDet.metadata.name
			));
                        telemetry.addLine(String.format(
			    Locale.US,
			    "XYZ %6.1f %6.1f %6.1f  (inch)",
			    detection.ftcPose.x,
			    detection.ftcPose.y,
			    detection.ftcPose.z
			));
                        telemetry.addLine(String.format(
			    Locale.US,
			    "PRY %6.1f %6.1f %6.1f  (deg)",
			    detection.ftcPose.pitch,
			    detection.ftcPose.roll,
			    detection.ftcPose.yaw
			));
                        telemetry.addLine(String.format(
			    Locale.US,
			    "RBE %6.1f %6.1f %6.1f  (inch, deg, deg)",
			    detection.ftcPose.range, 
			    detection.ftcPose.bearing,
			    detection.ftcPose.elevation
			));

                    } else {

                        telemetry.addLine(String.format(Locale.US, "\n==== (ID %d) Unknown", singleDet.id));
                        telemetry.addLine(String.format(Locale.US, "Center %6.0f %6.0f   (pixels)", singleDet.center.x, singleDet.center.y));
                    }

                } else {

                    AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                    telemetry.addLine(String.format(
		        Locale.US,
			"\n==== Tag Cluster (%s)",
			clusterDet.metadata.name
		    ));
                    telemetry.addLine(String.format(
		        Locale.US,
			"Percent tags found: %d",
			clusterDet.percentClusterFound
		    ));
                    telemetry.addLine(String.format(
			Locale.US,
			"XYZ %6.1f %6.1f %6.1f  (inch)",
			detection.ftcPose.x, detection.ftcPose.y,
			detection.ftcPose.z
		    ));
                    telemetry.addLine(String.format(
			Locale.US,
			"PRY %6.1f %6.1f %6.1f  (deg)",
			detection.ftcPose.pitch,
			detection.ftcPose.roll,
			detection.ftcPose.yaw
		    ));
                    telemetry.addLine(String.format(
			Locale.US,
			"RBE %6.1f %6.1f %6.1f  (inch, deg, deg)",
			detection.ftcPose.range,
			detection.ftcPose.bearing,
			detection.ftcPose.elevation
		    ));

                    if (gamepad1.y) {

                        if (!isFacing("RED SCORING", clusterDet)) {

                            XLeft = 0;
                            YLeft = 0;
                            XRight = (clusterDet.ftcPose.bearing >= 0.0) ? -0.2 : 0.2;

                        } else if (!isDistance("RED SCORING", clusterDet)) {

                            XLeft = 0;
                            YLeft = (clusterDet.ftcPose.range >= 60.0) ? -0.2 : 0.2;
                            XRight = 0;
                        }

                    } else if (gamepad1.a) {

                        if (!isFacing("RED AUDIENCE", clusterDet)) {

                            XLeft = 0;
                            YLeft = 0;
                            XRight = (clusterDet.ftcPose.bearing >= 0.0) ? -0.2 : 0.2;

                        } else if (!isDistance("RED AUDIENCE", clusterDet)) {

                            XLeft = 0;
                            YLeft = (clusterDet.ftcPose.range >= 60.0) ? -0.2 : 0.2;
                            XRight = 0;
                        }
                    }
                }
            }

            // Add "key" information to telemetry
            telemetry.addLine("\nkey:\nXYZ = X (Right), Y (Forward), Z (Up) dist.");
            telemetry.addLine("PRY = Pitch, Roll & Yaw (XYZ Rotation)");
            telemetry.addLine("RBE = Range, Bearing & Elevation");

            telemetry.update();

            // This is the mecanum drive mix
            // This layout of results in the ability to strafe, as well as forwards and turning.
            FL += YLeft - XLeft - XRight;
            FR += YLeft + XLeft + XRight;
            BL += YLeft + XLeft - XRight;
            BR += YLeft - XLeft + XRight;

            //Set Motor Speeds
            frontLeft.setPower(FL);
            frontRight.setPower(FR);
            backLeft.setPower(BL);
            backRight.setPower(BR);
        }

        vision.close();
    }

    private boolean isUp(String wanted, AprilTagClusterDetection wantedCluster) {

        return (
               wantedCluster.metadata.name.equals(wanted)
            && inRange(wantedCluster.ftcPose.roll, -90.0, 90.0)
        );
    }

    // Target range: 60
    // Target bearing: 0

    private boolean isFacing(String wanted, AprilTagClusterDetection wantedCluster) {

        return (
               inRange(wantedCluster.ftcPose.bearing, -2.0, 8.0)
            && wantedCluster.metadata.name.equals(wanted)
        );
    }

    private boolean isDistance(String wanted, AprilTagClusterDetection wantedCluster) {

        return (
               inRange(wantedCluster.ftcPose.range, 57.0, 63.0)
            && wantedCluster.metadata.name.equals(wanted)
        );
    }

    private boolean inRange(double test, double targetMin, double targetMax) {

        return (test <= targetMax && test >= targetMin);
    }
}
