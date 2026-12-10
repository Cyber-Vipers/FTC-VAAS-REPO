package org.firstinspires.ftc.teamcode.BioBuzz.HoneyComb.subsystems;

import android.graphics.Color;
import android.util.Size;

import com.bylazar.camerastream.PanelsCameraStream;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.SortOrder;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraCompatibilityManager;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.teamcode.SubsytemOrganizer.Subsystem;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.firstinspires.ftc.vision.opencv.PredominantColorProcessor;
import org.opencv.core.RotatedRect;

import java.util.List;

public class Vision implements Subsystem {
    public VisionPortal portal;
    private AprilTagProcessor aprilTagProcessor;
    private ColorBlobLocatorProcessor blobProcessor;
    private Position cameraPosition = new Position(DistanceUnit.INCH,
            0, 0, 0, 0);
    private YawPitchRollAngles cameraOrientation = new YawPitchRollAngles(AngleUnit.DEGREES,
            0, -90, 0, 0);

    private CameraStreamSource source;
    private static int VENDORID = 0x046D;
    private static int PRODUCTID = 0x0825;
    List<AprilTagDetection> aprilDetections;
    List<ColorBlobLocatorProcessor.Blob> blobs;
    Telemetry telemetry;
    public Vision(HardwareMap hwmap, Telemetry telemetry) {
        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setCameraPose(cameraPosition,cameraOrientation)
                .setDrawTagOutline(true)
                .build();
//        CameraCompatibilityManager.getInstance()
//                .addQuirk(VENDORID, PRODUCTID, CameraCompatibilityManager.Quirk.AVOID_LIB_USB_RESET_DEVICE);
        blobProcessor = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(ColorRange.YELLOW)
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
//                .setRoi(ImageRegion.asUnityCenterCoordinates(-0.75, 0.75, 0.75, -0.75))
                .setDrawContours(false)
                .setBlurSize(5)
                .setErodeSize(5)
                .setDilateSize(5)
                .build();
        portal = new VisionPortal.Builder()
                .setCamera(hwmap.get(WebcamName.class, "Webcam"))
                .addProcessor(aprilTagProcessor)
                .addProcessor(blobProcessor)
                .setCameraResolution(new Size(320,240))
                .build();
        this.telemetry = telemetry;
        PanelsCameraStream.INSTANCE.startStream(portal,30);
    }

    @Override
    public void update() {

        aprilDetections = aprilTagProcessor.getDetections();
        telemetry.addData("# AprilTags Detected", aprilDetections.size());
        for (AprilTagDetection detection : aprilDetections) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;
                telemetry.addData("Tag ID", singleDet.id);
                telemetry.addData("Translation X", singleDet.ftcPose.x);
                telemetry.addData("Translation Y", singleDet.ftcPose.y);
                telemetry.addData("Rotation", singleDet.ftcPose.yaw);
                telemetry.update();
            }
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                telemetry.addData("Position X", clusterDet.ftcPose.x);
                telemetry.addData("Position Y", clusterDet.ftcPose.y);
                telemetry.addData("Position Z", clusterDet.ftcPose.z);
            }
        }
        blobs = blobProcessor.getBlobs();
        ColorBlobLocatorProcessor.Util.filterByCriteria(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA,
                300, 20000,blobs);
        ColorBlobLocatorProcessor.Util.filterByArea(500,15000,blobs);
        ColorBlobLocatorProcessor.Util.filterByDensity(0.70,1.0,blobs);
        ColorBlobLocatorProcessor.Util.filterByAspectRatio(0.75,1.35,blobs);
        ColorBlobLocatorProcessor.Util.sortByArea(SortOrder.DESCENDING,blobs);
        telemetry.addLine("Ctr:(X,Y)  Area Dens Aspect Arc  Circ");
        for (ColorBlobLocatorProcessor.Blob b : blobs) {
            RotatedRect boxFit = b.getBoxFit();

            telemetry.addLine(String.format("(%3d,%3d) %5d %4.2f  %5.2f %3d %5.3f ",
                    (int) boxFit.center.x, (int) boxFit.center.y, b.getContourArea(), b.getDensity(),
                    b.getAspectRatio(), (int) b.getArcLength(), b.getCircularity()));
        }

        telemetry.update();
        }


}

