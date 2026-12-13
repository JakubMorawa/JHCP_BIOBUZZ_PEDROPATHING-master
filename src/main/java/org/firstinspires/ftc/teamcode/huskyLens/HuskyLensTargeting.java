package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;

/*
 * Distance + angle to a BIOBUZZ hive cell, using the 4 AprilTags under it.
 *
 * TEACH THE HUSKYLENS IN THIS ORDER (learned ID = order taught):
 *   IDs  1-4  = RED AUDIENCE cell     IDs  5-8  = RED SCORING cell
 *   IDs  9-12 = BLUE AUDIENCE cell    IDs 13-16 = BLUE SCORING cell
 * Inside each cell, teach the 4 tags in the SAME physical order (slot 1, 2, 3, 4).
 * Red alliance only looks at IDs 1-8. Blue alliance only looks at IDs 9-16.
 *
 * Each visible tag makes its own guess of where the middle of the 4 tags is
 * (tag position minus that slot's offset). The guesses are averaged, so the answer
 * stays about the same no matter which tags the camera sees.
 */
@Config
public class HuskyLensTargeting {

    public enum Alliance { RED, BLUE }

    // ---------- CAMERA (measure on robot) ----------
    public static double CAMERA_HEIGHT_IN = 10.0;          // lens height off floor
    public static double CAMERA_PITCH_DEG = 20.0;          // tilt up from level
    public static double CAMERA_YAW_DEG = 0.0;             // + = camera points right of robot front
    public static double CAMERA_FORWARD_OFFSET_IN = 0.0;   // camera ahead of robot center
    public static double CAMERA_RIGHT_OFFSET_IN = 0.0;     // camera right of robot center
    public static double FOCAL_LENGTH_PX = 240.0;          // PLACEHOLDER - get it from HuskyLens Calibration
    public static double IMAGE_WIDTH_PX = 320;
    public static double IMAGE_HEIGHT_PX = 240;

    // ---------- HIVE TAGS (measure on field) ----------
    public static double TAG_GROUP_CENTER_HEIGHT_IN = 30.0;   // height of the middle of the 4 tags
    public static double TAG_SIZE_IN = 6.5;                   // ONE tag's black square (focal calibration only)

    // Where each tag sits compared to the middle of the 4 tags, inches, seen from the shooting side.
    // Slot 1-4 = order you taught that cell's tags. PLACEHOLDER 2x2 square - MEASURE YOURS.
    // Tags on a standing face: fill in UP. Tags on a flat underside: fill in AWAY.
    private static final double[] TAG_RIGHT_IN = {-4,  4, -4,  4};   // + = right
    private static final double[] TAG_AWAY_IN  = { 0,  0,  0,  0};   // + = farther from robot
    private static final double[] TAG_UP_IN    = { 4,  4, -4, -4};   // + = up

    // ---------- BEHAVIOR ----------
    public static int TARGET_CELL = 0;                  // 0 = auto, 1 = AUDIENCE cell, 2 = SCORING cell
    public static int MIN_TAGS_VISIBLE = 1;             // ignore a cell with fewer tags than this
    public static double DISTANCE_SMOOTHING = 0.5;      // 1 = raw, lower = smoother
    public static double ANGLE_SMOOTHING = 0.5;         // 1 = raw, lower = smoother
    public static int LOST_TIMEOUT_MS = 300;            // keep last values this long after tags vanish
    public static int READ_INTERVAL_MS = 40;            // min time between camera reads
    public static boolean IMU_LEFT_TURN_IS_POSITIVE = true;   // turn robot left: does imu heading go up?

    private static final int TAGS_PER_CELL = 4;
    private static final String[] CELL_NAMES =
            {"RED AUDIENCE", "RED SCORING", "BLUE AUDIENCE", "BLUE SCORING"};

    // ---------- STATE ----------
    private HuskyLens huskyLens;
    private Alliance alliance = Alliance.RED;
    private boolean connected = false;

    private long lastReadNanos = 0;
    private long lastSeenNanos = 0;
    private boolean seenInLastRead = false;
    private HuskyLens.Block[] lastBlocks = null;

    private int trackedCell = 0;     // 1 or 2, 0 = none
    private int tagsSeen = 0;
    private double distanceIn = Double.NaN;
    private double bearingDeg = Double.NaN;
    private double fieldHeadingToHiveDeg = Double.NaN;   // fixed direction in IMU frame

    private static class CellFix {
        int cell;
        int tagCount;
        double forwardIn;   // middle of tags, from robot center
        double rightIn;
    }

    // ---------- PUBLIC API ----------

    public void init(HardwareMap hardwareMap, String deviceName, Alliance alliance) {
        this.alliance = alliance;
        huskyLens = hardwareMap.get(HuskyLens.class, deviceName);
        connected = huskyLens.knock();
        if (connected) {
            huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
        }
    }

    // Call once per loop with current IMU heading (degrees).
    public void update(double imuHeadingDeg) {
        if (!connected) return;

        long now = System.nanoTime();
        if (now - lastReadNanos < READ_INTERVAL_MS * 1_000_000L) return;
        lastReadNanos = now;

        lastBlocks = huskyLens.blocks();
        CellFix fix = findBestCell(lastBlocks);
        if (fix == null) {
            seenInLastRead = false;
            return;
        }

        double newDistance = Math.hypot(fix.forwardIn, fix.rightIn);
        double newBearing = Math.toDegrees(Math.atan2(fix.rightIn, fix.forwardIn));

        // Save the hive direction as a fixed IMU heading (so turret math works between camera frames)
        double turnSign = IMU_LEFT_TURN_IS_POSITIVE ? -1.0 : 1.0;
        double newFieldHeading = imuHeadingDeg + turnSign * newBearing;

        boolean sameTargetAsBefore = hasTarget() && fix.cell == trackedCell
                && !Double.isNaN(distanceIn) && !Double.isNaN(fieldHeadingToHiveDeg);
        if (sameTargetAsBefore) {
            distanceIn += DISTANCE_SMOOTHING * (newDistance - distanceIn);
            fieldHeadingToHiveDeg = wrapDegrees(fieldHeadingToHiveDeg
                    + ANGLE_SMOOTHING * wrapDegrees(newFieldHeading - fieldHeadingToHiveDeg));
        } else {
            distanceIn = newDistance;
            fieldHeadingToHiveDeg = wrapDegrees(newFieldHeading);
        }

        bearingDeg = newBearing;
        trackedCell = fix.cell;
        tagsSeen = fix.tagCount;
        seenInLastRead = true;
        lastSeenNanos = now;
    }

    public boolean hasTarget() {
        return lastSeenNanos != 0 && (System.nanoTime() - lastSeenNanos) <= LOST_TIMEOUT_MS * 1_000_000L;
    }

    public boolean isSeenInLastRead() { return seenInLastRead; }
    public boolean isConnected() { return connected; }
    public double getDistanceIn() { return distanceIn; }         // robot center to middle of tags, inches
    public double getBearingDeg() { return bearingDeg; }         // + = hive is to the right
    public int getTagsSeen() { return tagsSeen; }
    public HuskyLens.Block[] getLastBlocks() { return lastBlocks; }

    // Turret angle: robot-relative, + = right. Keeps working from the IMU if the tags are lost.
    public double getTurretAngleDeg(double imuHeadingDeg) {
        if (Double.isNaN(fieldHeadingToHiveDeg)) return Double.NaN;
        double turnSign = IMU_LEFT_TURN_IS_POSITIVE ? -1.0 : 1.0;
        return wrapDegrees(turnSign * (fieldHeadingToHiveDeg - imuHeadingDeg));
    }

    // Call after resetting the IMU (old heading is in the old IMU frame).
    public void resetHeadingMemory() { fieldHeadingToHiveDeg = Double.NaN; }

    // AUTO -> AUDIENCE -> SCORING -> AUTO
    public void cycleTargetCell() {
        TARGET_CELL = (TARGET_CELL + 1) % 3;
        lastSeenNanos = 0;
        seenInLastRead = false;
        distanceIn = Double.NaN;
        bearingDeg = Double.NaN;
        fieldHeadingToHiveDeg = Double.NaN;
        trackedCell = 0;
        tagsSeen = 0;
    }

    public String getTargetLabel() {
        return TARGET_CELL == 0 ? "AUTO" : cellName(TARGET_CELL);
    }

    public String getTrackedLabel() {
        return (hasTarget() && trackedCell > 0) ? cellName(trackedCell) : "none";
    }

    // For calibration screen: what is this learned ID?
    public String describeTagId(int id) {
        if (id < 1) return "NOT LEARNED";
        if (id > CELL_NAMES.length * TAGS_PER_CELL) return "UNKNOWN ID";
        return CELL_NAMES[(id - 1) / TAGS_PER_CELL] + " #" + ((id - 1) % TAGS_PER_CELL + 1);
    }

    // One tag's guess of {forward, right} inches from robot center to the middle of the 4 tags.
    // Null if tag is not learned or the math has no answer.
    public double[] estimateCellCenterFromTag(HuskyLens.Block tag) {
        if (tag.id < 1) return null;
        int slot = (tag.id - 1) % TAGS_PER_CELL;

        double pixelsRight = tag.x - IMAGE_WIDTH_PX / 2.0;
        double pixelsUp = IMAGE_HEIGHT_PX / 2.0 - tag.y;
        double pitch = Math.toRadians(CAMERA_PITCH_DEG);

        // Ray from camera through the tag pixel, tilted by camera pitch
        double rayRight = pixelsRight;
        double rayUp = pixelsUp * Math.cos(pitch) + FOCAL_LENGTH_PX * Math.sin(pitch);
        double rayForward = FOCAL_LENGTH_PX * Math.cos(pitch) - pixelsUp * Math.sin(pitch);

        // Walk the ray until it hits this tag's height
        double tagHeightIn = TAG_GROUP_CENTER_HEIGHT_IN + TAG_UP_IN[slot];
        double heightAboveCameraIn = tagHeightIn - CAMERA_HEIGHT_IN;
        if (Math.abs(rayUp) < 1e-3) return null;
        double rayScale = heightAboveCameraIn / rayUp;
        if (rayScale <= 0) return null;

        double forwardFromCamera = rayScale * rayForward;
        double rightFromCamera = rayScale * rayRight;

        // Camera aim + camera position -> robot center
        double yaw = Math.toRadians(CAMERA_YAW_DEG);
        double tagForwardIn = forwardFromCamera * Math.cos(yaw) - rightFromCamera * Math.sin(yaw) + CAMERA_FORWARD_OFFSET_IN;
        double tagRightIn = forwardFromCamera * Math.sin(yaw) + rightFromCamera * Math.cos(yaw) + CAMERA_RIGHT_OFFSET_IN;

        // Slide from this tag back to the middle of the 4 tags
        return new double[]{tagForwardIn - TAG_AWAY_IN[slot], tagRightIn - TAG_RIGHT_IN[slot]};
    }

    // ---------- INTERNALS ----------

    private String cellName(int cell) {
        int firstCellIndex = (alliance == Alliance.BLUE) ? 2 : 0;
        return CELL_NAMES[firstCellIndex + cell - 1];
    }

    // Averages all visible tags of each cell, returns the better cell (most tags, then biggest).
    private CellFix findBestCell(HuskyLens.Block[] blocks) {
        if (blocks == null) return null;

        int firstCluster = (alliance == Alliance.BLUE) ? 3 : 1;   // clusters 1-2 red, 3-4 blue

        // index 0 = AUDIENCE cell, 1 = SCORING cell
        int[] tagCount = new int[2];
        double[] weightSum = new double[2];
        double[] forwardSum = new double[2];
        double[] rightSum = new double[2];

        for (HuskyLens.Block tag : blocks) {
            if (tag.id < 1) continue;                                  // not learned
            int cluster = (tag.id - 1) / TAGS_PER_CELL + 1;
            int cellIndex = cluster - firstCluster;
            if (cellIndex < 0 || cellIndex > 1) continue;              // other alliance's tag
            if (TARGET_CELL > 0 && cellIndex != TARGET_CELL - 1) continue;

            double[] center = estimateCellCenterFromTag(tag);
            if (center == null) continue;

            double weight = Math.max(1, Math.max(tag.width, tag.height));   // big tags count more
            tagCount[cellIndex]++;
            weightSum[cellIndex] += weight;
            forwardSum[cellIndex] += weight * center[0];
            rightSum[cellIndex] += weight * center[1];
        }

        int best = -1;
        for (int i = 0; i < 2; i++) {
            if (tagCount[i] < Math.max(1, MIN_TAGS_VISIBLE)) continue;
            if (best < 0 || tagCount[i] > tagCount[best]
                    || (tagCount[i] == tagCount[best] && weightSum[i] > weightSum[best])) {
                best = i;
            }
        }
        if (best < 0) return null;

        CellFix fix = new CellFix();
        fix.cell = best + 1;
        fix.tagCount = tagCount[best];
        fix.forwardIn = forwardSum[best] / weightSum[best];
        fix.rightIn = rightSum[best] / weightSum[best];
        return fix;
    }

    private static double wrapDegrees(double degrees) {
        while (degrees > 180) degrees -= 360;
        while (degrees <= -180) degrees += 360;
        return degrees;
    }
}
