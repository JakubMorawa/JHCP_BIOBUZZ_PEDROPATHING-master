
package org.firstinspires.ftc.teamcode;
 
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
 
/**
 * Test/calibration OpMode for HuskyLensTargeting. No driving, no motors - just telemetry.
 *
 * 1) FOCAL LENGTH: put the robot square-on to the tag, measure the real distance from the lens to the tag,
 *    set KNOWN_DISTANCE_IN (Dashboard or here), and copy "Focal length est" into
 *    HuskyLensTargeting.FOCAL_LENGTH_PX. Repeat at 2-3 distances and average.
 * 2) DISTANCE CHECK: with the tag centered at several tape-measured distances, compare "Distance" to the
 *    tape measure. If it is off by a growing percentage, re-measure CAMERA_PITCH_DEG / CAMERA_HEIGHT_IN /
 *    TAG_HEIGHT_IN. Also try USE_TAG_SIZE_DISTANCE and see which agrees better.
 * 3) BEARING CHECK: tag to the right of the robot front should read a POSITIVE bearing.
 * 4) IMU / TURRET CHECK: look at the tag, then turn the robot LEFT by hand. "Turret target" should go UP
 *    (the tag swings to the right of the robot). If it goes down, flip HuskyLensTargeting.IMU_CCW_POSITIVE.
 *    Then cover the lens - the turret target should keep updating from the IMU alone.
 */
@Config
@TeleOp(name = "HuskyLens Calibration", group = "Test")
public class HuskyLensCalibration extends LinearOpMode {
 
    /** Real tape-measured distance from lens to tag for the focal length estimate, inches. */
    public static double KNOWN_DISTANCE_IN = 48.0;
 
    @Override
    public void runOpMode() {
        TestBenchIMU imu = new TestBenchIMU();
        HuskyLensTargeting tag = new HuskyLensTargeting();
 
        imu.init(hardwareMap);
        tag.init(hardwareMap, "huskylens");
 
        telemetry.addData("HuskyLens", tag.isConnected() ? "Connected" : "NOT FOUND - check config name/wiring");
        telemetry.update();
 
        waitForStart();
 
        while (opModeIsActive()) {
            double heading = imu.getHeading();
            tag.update(heading);
 
            telemetry.addData("HuskyLens", tag.isConnected() ? "Connected" : "NOT CONNECTED");
            telemetry.addData("Tags in view", tag.getBlockCount());
            telemetry.addData("Tracking", tag.isVisibleNow() ? "VISIBLE" : (tag.hasTarget() ? "holding last" : "none"));
 
            HuskyLens.Block b = tag.getLastBlock();
            if (b != null) {
                telemetry.addData("Raw (id x y w h)", "%d  %d  %d  %d  %d", b.id, b.x, b.y, b.width, b.height);
            }
 
            telemetry.addLine("--- Calibration ---");
            telemetry.addData("Known distance (in)", KNOWN_DISTANCE_IN);
            telemetry.addData("Focal length est (px)", "%.1f", tag.estimateFocalLengthPx(KNOWN_DISTANCE_IN));
            telemetry.addData("Focal length in use (px)", HuskyLensTargeting.FOCAL_LENGTH_PX);
 
            telemetry.addLine("--- Output ---");
            telemetry.addData("Distance (in)", "%.1f", tag.getDistanceIn());
            telemetry.addData("Bearing (deg, +right)", "%.1f", tag.getBearingDeg());
            telemetry.addData("IMU heading", "%.1f", heading);
            telemetry.addData("Turret target (deg, +right)", "%.1f", tag.getTurretAngleDeg(heading));
            telemetry.update();
        }
    }
}
