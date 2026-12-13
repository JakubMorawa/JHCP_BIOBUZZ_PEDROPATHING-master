package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * HuskyLens AprilTag targeting.
 *
 * The HuskyLens only reports where the tag is in the 320x240 image (center x/y, width, height).
 * This class turns that into real-world numbers using the camera mounting geometry:
 *
 *   distance  - horizontal distance (inches) from the robot center / turret pivot to the tag
 *   bearing   - angle (degrees) from robot front to the tag.  + = tag is to the RIGHT (clockwise)
 *   turret    - bearing re-computed from the IMU, so it keeps tracking even when the tag is
 *               briefly out of view or between camera frames
 *
 * Distance math (default): the pixel under the tag center is a ray leaving the camera. We rotate that
 * ray by the camera pitch, then find where it reaches the tag's height:
 *      scale = (TAG_HEIGHT - CAMERA_HEIGHT) / ray_up
 * That gives forward/right offsets on the floor plane. Optionally you can use the tag's apparent size
 * instead (USE_TAG_SIZE_DISTANCE) - see the notes on that flag.
 *
 * Usage:
 *   tag.init(hardwareMap, "huskylens");
 *   loop: tag.update(imu.getHeading());
 *         if (tag.hasTarget()) { dist = tag.getDistanceIn(); }
 *         turretAngle = tag.getTurretAngleDeg(imu.getHeading());
 *
 * All the public static fields are editable live in FTC Dashboard (the class is @Config).
 */
@Config
public class HuskyLensTargeting {

    // ------------------------------------------------------------------
    // CAMERA MOUNTING  (measure these on your robot!)
    // ------------------------------------------------------------------
    /** Lens height above the floor, inches. */
    public static double CAMERA_HEIGHT_IN = 10.0;
    /** Camera tilt UP from level, degrees (+ = looking up). Measure with a phone level app. */
    public static double CAMERA_PITCH_DEG = 20.0;
    /** Camera rotation about vertical, degrees. + = camera aimed to the right of robot front. */
    public static double CAMERA_YAW_DEG = 0.0;
    /** How far the camera sits in FRONT of the robot center / turret pivot, inches (- = behind). */
    public static double CAMERA_FORWARD_OFFSET_IN = 0.0;
    /** How far the camera sits to the RIGHT of the robot center / turret pivot, inches (- = left). */
    public static double CAMERA_RIGHT_OFFSET_IN = 0.0;

    // ------------------------------------------------------------------
    // TARGET
    // ------------------------------------------------------------------
    /** Height of the CENTER of the AprilTag above the floor, inches. */
    public static double TAG_HEIGHT_IN = 30.0;
    /** Side length of the tag's black square, inches (only used by the size-based distance + calibration). */
    public static double TAG_SIZE_IN = 6.5;
    /**
     * Which tag to track. NOTE: the HuskyLens reports the LEARNED id (order you taught it, 1, 2, ...),
     * and 0 for tags it has not learned - not the number encoded in the AprilTag.
     * -1 = accept any tag and use the biggest (closest) one in view.
     */
    public static int TAG_ID = -1;

    // ------------------------------------------------------------------
    // CAMERA OPTICS  (HuskyLens image is 320 x 240)
    // ------------------------------------------------------------------
    public static double IMAGE_WIDTH_PX = 320;
    public static double IMAGE_HEIGHT_PX = 240;
    /** PLACEHOLDER - run the HuskyLensCalibration OpMode to measure the real value. */
    public static double FOCAL_LENGTH_PX = 240.0;

    // ------------------------------------------------------------------
    // BEHAVIOR
    // ------------------------------------------------------------------
    /**
     * false = distance from camera height / pitch / tag height (geometry).
     *         Best when the tag is clearly above or below the camera's level (e.g. camera tilted up).
     *         Gets noisy if the tag sits almost exactly level with the lens.
     * true  = distance from the tag's pixel size. Does not need the height numbers, but a 320x240
     *         image only gives a few dozen pixels of tag, so it is coarse at long range.
     */
    public static boolean USE_TAG_SIZE_DISTANCE = false;
    /** Smoothing for distance: 1.0 = raw, lower = smoother but laggier. */
    public static double DISTANCE_ALPHA = 0.5;
    /** Smoothing for the field-fixed heading to the tag: 1.0 = raw, lower = smoother. */
    public static double HEADING_ALPHA = 0.5;
    /** Keep reporting the last good values for this long after the tag disappears. */
    public static int LOST_TIMEOUT_MS = 300;
    /** Minimum time between HuskyLens I2C reads. Raise this if your loop feels sluggish. */
    public static int UPDATE_INTERVAL_MS = 40;
    /**
     * IMU sign convention. true = imu.getHeading() INCREASES when the robot turns LEFT (counter-clockwise),
     * which is the FTC default. Test: turn the robot left by hand - if heading goes up, leave this true.
     */
    public static boolean IMU_CCW_POSITIVE = true;

    // ------------------------------------------------------------------
    // State
    // ------------------------------------------------------------------
    private HuskyLens huskyLens;
    private boolean connected = false;

    private long lastReadNs = 0;
    private long lastSeenNs = 0;
    private boolean visibleNow = false;
    private int blockCount = 0;
    private HuskyLens.Block lastBlock = null;

    private double distanceIn = Double.NaN;
    private double bearingDeg = Double.NaN;
    /** Heading to the tag in the IMU's own frame - a fixed direction in the world. */
    private double absHeadingDeg = Double.NaN;

    // ------------------------------------------------------------------
    // Public API
    // ------------------------------------------------------------------

    /** @param name the device name in your robot configuration (e.g. "huskylens"). */
    public void init(HardwareMap hardwareMap, String name) {
        huskyLens = hardwareMap.get(HuskyLens.class, name);
        connected = huskyLens.knock();
        if (connected) {
            huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
        }
    }

    /** Call once per loop. Pass the current IMU heading in degrees. */
    public void update(double imuHeadingDeg) {
        if (!connected) return;

        long now = System.nanoTime();
        if (now - lastReadNs < UPDATE_INTERVAL_MS * 1_000_000L) return;
        lastReadNs = now;

        HuskyLens.Block[] blocks = huskyLens.blocks();
        blockCount = (blocks == null) ? 0 : blocks.length;

        HuskyLens.Block block = pickBlock(blocks);
        double[] fr = (block == null) ? null : solve(block);   // {forward, right} from robot center
        if (fr == null) {
            visibleNow = false;
            return;
        }

        double dist = Math.hypot(fr[0], fr[1]);
        double bear = Math.toDegrees(Math.atan2(fr[1], fr[0]));

        // Turn the robot-relative bearing into a fixed heading in the IMU frame.
        double s = IMU_CCW_POSITIVE ? -1.0 : 1.0;
        double newAbs = imuHeadingDeg + s * bear;

        boolean tracking = hasTarget() && !Double.isNaN(distanceIn) && !Double.isNaN(absHeadingDeg);
        if (tracking) {
            distanceIn += DISTANCE_ALPHA * (dist - distanceIn);
            absHeadingDeg = wrap(absHeadingDeg + HEADING_ALPHA * wrap(newAbs - absHeadingDeg));
        } else {
            distanceIn = dist;
            absHeadingDeg = wrap(newAbs);
        }

        bearingDeg = bear;
        lastBlock = block;
        visibleNow = true;
        lastSeenNs = now;
    }

    /** True while we have a recent (within LOST_TIMEOUT_MS) tag measurement. Use this to gate auto-aim/auto-velocity. */
    public boolean hasTarget() {
        return lastSeenNs != 0 && (System.nanoTime() - lastSeenNs) <= LOST_TIMEOUT_MS * 1_000_000L;
    }

    /** True only if the most recent HuskyLens read actually contained the tag. */
    public boolean isVisibleNow() { return visibleNow; }

    public boolean isConnected() { return connected; }

    /** Horizontal distance from robot center / turret pivot to the tag, inches (smoothed). NaN if never seen. */
    public double getDistanceIn() { return distanceIn; }

    /** Latest robot-relative angle to the tag, degrees. + = tag is to the right. NaN if never seen. */
    public double getBearingDeg() { return bearingDeg; }

    /**
     * Angle a turret should be at to face the tag: robot-relative, degrees, + = clockwise (right), range -180..180.
     * Uses the last camera fix plus how far the robot has rotated since (from the IMU), so it stays correct
     * between camera frames and while the tag is out of view. Returns NaN until the tag has been seen once.
     */
    public double getTurretAngleDeg(double imuHeadingDeg) {
        if (Double.isNaN(absHeadingDeg)) return Double.NaN;
        double s = IMU_CCW_POSITIVE ? -1.0 : 1.0;
        return wrap(s * (absHeadingDeg - imuHeadingDeg));
    }

    /** Call after you reset/re-init the IMU - the stored heading is in the old IMU frame. */
    public void resetHeadingMemory() { absHeadingDeg = Double.NaN; }

    /** Milliseconds since the tag was last seen (huge number if never). */
    public long getTargetAgeMs() {
        return lastSeenNs == 0 ? Long.MAX_VALUE : (System.nanoTime() - lastSeenNs) / 1_000_000L;
    }

    public int getBlockCount() { return blockCount; }

    /** Last block used for a measurement (may be stale). Null if none yet. */
    public HuskyLens.Block getLastBlock() { return lastBlock; }

    /**
     * Calibration helper: with the robot square-on to the tag at a known distance (measured from the lens,
     * straight out along the camera's view), returns the focal length in pixels to put in FOCAL_LENGTH_PX.
     */
    public double estimateFocalLengthPx(double knownDistanceIn) {
        if (lastBlock == null) return Double.NaN;
        return Math.max(lastBlock.width, lastBlock.height) * knownDistanceIn / TAG_SIZE_IN;
    }

    // ------------------------------------------------------------------
    // Internals
    // ------------------------------------------------------------------

    private HuskyLens.Block pickBlock(HuskyLens.Block[] blocks) {
        if (blocks == null) return null;
        HuskyLens.Block best = null;
        for (HuskyLens.Block b : blocks) {
            if (TAG_ID >= 0 && b.id != TAG_ID) continue;
            if (best == null || b.width * b.height > best.width * best.height) best = b;
        }
        return best;
    }

    /** Returns {forward, right} inches from the robot center to the tag, or null if the math has no valid answer. */
    private double[] solve(HuskyLens.Block b) {
        double dx = b.x - IMAGE_WIDTH_PX / 2.0;          // + = right of image center
        double dy = IMAGE_HEIGHT_PX / 2.0 - b.y;         // + = above image center
        double f = FOCAL_LENGTH_PX;
        double pitch = Math.toRadians(CAMERA_PITCH_DEG);

        // Ray through the tag center, camera frame (x right, y up, z forward) rotated by camera pitch into a level frame.
        double rayRight = dx;
        double rayUp = dy * Math.cos(pitch) + f * Math.sin(pitch);
        double rayFwd = f * Math.cos(pitch) - dy * Math.sin(pitch);

        double scale;
        if (USE_TAG_SIZE_DISTANCE) {
            double sizePx = Math.max(b.width, b.height);
            if (sizePx < 1) return null;
            scale = TAG_SIZE_IN / sizePx;
        } else {
            double dh = TAG_HEIGHT_IN - CAMERA_HEIGHT_IN;
            if (Math.abs(rayUp) < 1e-3) return null;     // ray is level - tag height can't be solved
            scale = dh / rayUp;
            if (scale <= 0) return null;                 // ray points away from the tag's height
        }

        double fwdCam = scale * rayFwd;
        double rightCam = scale * rayRight;

        // Account for the camera being yawed, then offset to the robot center / turret pivot.
        double yaw = Math.toRadians(CAMERA_YAW_DEG);
        double fwd = fwdCam * Math.cos(yaw) - rightCam * Math.sin(yaw) + CAMERA_FORWARD_OFFSET_IN;
        double right = fwdCam * Math.sin(yaw) + rightCam * Math.cos(yaw) + CAMERA_RIGHT_OFFSET_IN;
        return new double[]{fwd, right};
    }

    private static double wrap(double deg) {
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }
}
