package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/*
 * Test screen. No driving. Set TEST_BLUE_ALLIANCE before pressing INIT.
 *
 * 1) Tag lines: check each tag shows the cell + slot you expect (NOT LEARNED = teach it).
 * 2) Focal length: point at ONE tag square-on, set KNOWN_DISTANCE_IN to the tape-measured
 *    distance, copy "Focal length est" into HuskyLensTargeting.FOCAL_LENGTH_PX.
 * 3) Offset check: tags of the SAME cell should show about the SAME "dist". If one is off,
 *    fix that slot's offset in HuskyLensTargeting. Then compare "Distance" to a tape measure.
 * 4) Turn robot LEFT by hand: "Turret target" should go UP. If not, flip IMU_LEFT_TURN_IS_POSITIVE.
 * Gamepad 1 A = cycle target cell (AUTO / AUDIENCE / SCORING).
 */
@Config
@TeleOp(name = "HuskyLens Calibration", group = "Test")
public class HuskyLensCalibration extends LinearOpMode {

    public static double KNOWN_DISTANCE_IN = 48.0;
    public static boolean TEST_BLUE_ALLIANCE = false;

    @Override
    public void runOpMode() {
        TestBenchIMU imu = new TestBenchIMU();
        HuskyLensTargeting tag = new HuskyLensTargeting();

        imu.init(hardwareMap);
        tag.init(hardwareMap, "huskylens",
                TEST_BLUE_ALLIANCE ? HuskyLensTargeting.Alliance.BLUE : HuskyLensTargeting.Alliance.RED);

        telemetry.addData("HuskyLens", tag.isConnected() ? "Connected" : "NOT FOUND - check config name/wiring");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double heading = imu.getHeading();
            tag.update(heading);

            if (gamepad1.aWasPressed()) {
                tag.cycleTargetCell();
            }

            telemetry.addData("Alliance", TEST_BLUE_ALLIANCE ? "BLUE" : "RED");

            // ---- every tag the camera sees ----
            HuskyLens.Block[] blocks = tag.getLastBlocks();
            telemetry.addData("Tags in view", blocks == null ? 0 : blocks.length);

            double biggestTagPixels = 0;
            int linesShown = 0;
            if (blocks != null) {
                for (HuskyLens.Block block : blocks) {
                    biggestTagPixels = Math.max(biggestTagPixels, Math.max(block.width, block.height));
                    if (linesShown >= 8) continue;
                    linesShown++;

                    double[] center = tag.estimateCellCenterFromTag(block);
                    String distanceText = (center == null) ? "--" : String.format("%.1f", Math.hypot(center[0], center[1]));
                    telemetry.addData("Tag " + linesShown, "id %d  %s  x%d y%d  %dx%d  dist %s",
                            block.id, tag.describeTagId(block.id), block.x, block.y, block.width, block.height, distanceText);
                }
            }

            telemetry.addLine("--- Focal length ---");
            double focalLengthEstimate = (biggestTagPixels > 0)
                    ? biggestTagPixels * KNOWN_DISTANCE_IN / HuskyLensTargeting.TAG_SIZE_IN
                    : Double.NaN;
            telemetry.addData("Known distance (in)", KNOWN_DISTANCE_IN);
            telemetry.addData("Focal length est (px)", "%.1f", focalLengthEstimate);
            telemetry.addData("Focal length in use (px)", HuskyLensTargeting.FOCAL_LENGTH_PX);

            telemetry.addLine("--- Result ---");
            telemetry.addData("Target cell (A)", tag.getTargetLabel());
            telemetry.addData("Tracking / tags used", "%s / %d", tag.getTrackedLabel(), tag.getTagsSeen());
            telemetry.addData("Distance (in)", "%.1f", tag.getDistanceIn());
            telemetry.addData("Bearing (deg, +right)", "%.1f", tag.getBearingDeg());
            telemetry.addData("IMU heading", "%.1f", heading);
            telemetry.addData("Turret target (deg, +right)", "%.1f", tag.getTurretAngleDeg(heading));
            telemetry.update();
        }
    }
}
