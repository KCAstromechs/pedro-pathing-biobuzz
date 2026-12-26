/**
 * Names of clusters are "RED/BLUE" "SCORING/AUDIENCE"
 * Use "RED AUDIENCE" as the first cluster to shoot at for AutoRight on RED
 * Use "BLUE SCORING" as the first cluster to shoot at for AutoRight on BLUE
 */
package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Size;

import com.pedropathing.ivy.Command;

import static com.pedropathing.ivy.commands.Commands.*;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.VuforiaLocalizer; // DOESN'T exist D:
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

public class AprilTagWebcam {

//    private Mode mode = Mode.IDLE;
    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;

    private List<AprilTagDetection> detectedTags = new ArrayList<>();
    private Telemetry telemetry;
    private long exposureMS = 200;
    private ExposureControl exposureControl;
    private final boolean showFullTelemetry = true;
    private boolean aprilTagSeenInLastScan = false;

    public AprilTagWebcam(Robot robot) {

        // Create/declare/assign aprilTagProcessor
        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES) // consider changing to inches instead of cm?
                .build();

        // Create/declare/assign visionPortal
        VisionPortal.Builder builder = new VisionPortal.Builder();

        builder.setCamera(robot.hardwareMap.get(WebcamName.class, "Webcam 1"));
        builder.setCameraResolution(new Size(640, 480));
        builder.addProcessor(aprilTagProcessor);

        visionPortal = builder.build();
        exposureControl = visionPortal.getCameraControl(ExposureControl.class);
        exposureControl.setExposure(exposureMS, TimeUnit.MILLISECONDS);

        telemetry.addData("exposure (i think plz idk man)", exposureControl.getExposure(TimeUnit.MILLISECONDS));
        telemetry = robot.telemetry;
        telemetry.addLine("Webcam Initialization Complete");
    }

    public Command periodic() {
        return infinite(() -> {
            update();
            if (showFullTelemetry) {
                for (AprilTagDetection tagDetection : detectedTags) {
                    displayDetectionTelemetry(tagDetection);
                }
            }
        });
    }

    /**
     * Scans to see if cluster `name` is visible for `Ms` milliseconds.
     * Sets aprilTagSeenInLastScan to true if visible at least once while command is active.
     * @param clusterName name of cluster that you're trying to scan/look for
     * @param Ms scan duration in milliseconds
     */
    public Command scanForAprilTag(String clusterName, double Ms) {
        aprilTagSeenInLastScan = false;

        return infinite(() -> {
            if (isClusterVisible(clusterName)) {
                aprilTagSeenInLastScan = true;
            }
        }).raceWith(waitMs(Ms));
    }
//    public Command setScanning() {
//        return instant(() -> mode = Mode.SCANNING);
//    }
//    public Command setIdle() {
//        return instant(() -> mode = Mode.IDLE);
//    }
    public boolean sawDesiredClusterInLastScan() {
        return aprilTagSeenInLastScan;
    }

    public void update() {
        detectedTags = aprilTagProcessor.getDetections();
    }

    public List<AprilTagDetection> getDetectedTags() {
        return detectedTags;
    }

    //    public ExposureControl getExposureControl() {
//        return exposureControl;
//    }


// TODO fix this function
    public void displayDetectionTelemetry(AprilTagDetection detectedTag) {
        if (detectedTag == null) {return;}
        if (detectedTag instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster =
                    (AprilTagClusterDetection) detectedTag;

            telemetry.addLine(String.format(
                    "\n==== %s", cluster.metadata.name));

            telemetry.addLine(String.format(
                    "XYZ %6.1f %6.1f %6.1f (inch)",
                    detectedTag.ftcPose.x,
                    detectedTag.ftcPose.y,
                    detectedTag.ftcPose.z));

            telemetry.addLine(String.format(
                    "PRY %6.1f %6.1f %6.1f (deg)",
                    detectedTag.ftcPose.pitch,
                    detectedTag.ftcPose.roll,
                    detectedTag.ftcPose.yaw));

            telemetry.addLine(String.format(
                    "RBE %6.1f %6.1f %6.1f (inch, deg, deg)",
                    detectedTag.ftcPose.range,
                    detectedTag.ftcPose.bearing,
                    detectedTag.ftcPose.elevation));

            telemetry.addLine(String.format(
                    "Cluster Found: %d%%",
                    cluster.percentClusterFound));
        }
    }

    public AprilTagClusterDetection getClusterByName(String name) {

        if (name == null) {
            return null;
        }

        for (AprilTagDetection detection : detectedTags) {

            if (detection instanceof AprilTagClusterDetection) {

                AprilTagClusterDetection cluster =
                        (AprilTagClusterDetection) detection;

                if (cluster.metadata.name.equalsIgnoreCase(name)) {
                    return cluster;
                }
            }
        }

        return null;
    }

    public List<AprilTagClusterDetection> getVisibleClusters() {

        List<AprilTagClusterDetection> clusters = new ArrayList<>();

        for (AprilTagDetection detection : detectedTags) {

            if (detection instanceof AprilTagClusterDetection) {
                clusters.add((AprilTagClusterDetection) detection);
            }
        }

        return clusters;
    }

    /**
     * Gets name of target cluster. Returns null if no clusters detected
     * @return
     */
    public boolean isClusterVisible(String clusterName) {
        AprilTagClusterDetection target = getClusterByName(clusterName);
        return target != null;
    }

    public void stop() {
        if (visionPortal != null) { // if still an instance of visionPortal, then close
            visionPortal.close();
        }
    }

    public VisionPortal getVisionPortal() {
        return visionPortal;
    }

//    public double getExposure() {
//        return exposureControl.getExposure(TimeUnit.MILLISECONDS);
//    }
//
//    enum Mode {
//        IDLE,
//        SCANNING
//    }
}