package org.firstinspires.ftc.teamcode;

/**
 * Converts distance-to-tag (inches) into a shooter velocity (encoder ticks per second).
 *
 * Shooter physics are messy, so this uses a table of measured points instead of a formula.
 * For a distance that falls BETWEEN two table rows, it blends the two velocities in proportion
 * to how close the distance is to each row (linear interpolation).
 *
 * Example with rows (48 in -> 1250) and (72 in -> 1400):
 *   a distance of 60 in is exactly halfway between 48 and 72, so the result is halfway
 *   between 1250 and 1400 = 1325.
 *
 * How to tune: park at a distance (read it from the HuskyLens telemetry), find the lowest velocity
 * that scores reliably, and write the pair into the two arrays below. Do this every 12-24 inches.
 */
public class ShooterVelocityTable {

    /**
     * Last-resort velocity, returned whenever the table cannot give a trustworthy answer
     * (no valid distance, or the table itself is set up wrong). Change it once you know a good all-round value.
     */
    public static final double DEFAULT_VELOCITY_TICKS_PER_SEC = 1350;

    // TUNE ME. These two arrays are a table read top to bottom:
    //   DISTANCES_IN[0] pairs with VELOCITIES_TICKS_PER_SEC[0], [1] with [1], and so on.
    // Rules: same number of entries in both, and distances sorted smallest to largest.
    // The values below are PLACEHOLDERS, not measured.
    private static final double[] DISTANCES_IN = {24, 48, 72, 96, 120};
    private static final double[] VELOCITIES_TICKS_PER_SEC = {1100, 1250, 1400, 1600, 1800};

    /**
     * @param distanceIn distance from the robot to the tag, in inches
     * @return shooter velocity in ticks per second
     */
    public double getVelocity(double distanceIn) {

        // EXCLUDES: distances that make no sense (never seen the tag = NaN, infinite, zero or negative).
        // We can't look anything up with these, so use the last-resort default.
        if (Double.isNaN(distanceIn) || Double.isInfinite(distanceIn) || distanceIn <= 0) {
            return DEFAULT_VELOCITY_TICKS_PER_SEC;
        }

        // EXCLUDES: a broken table (empty, or the two arrays have different lengths).
        // Better to shoot at the default than to crash or read past the end of an array.
        if (DISTANCES_IN.length == 0 || DISTANCES_IN.length != VELOCITIES_TICKS_PER_SEC.length) {
            return DEFAULT_VELOCITY_TICKS_PER_SEC;
        }

        int lastRow = DISTANCES_IN.length - 1;
        double closestMeasuredDistance = DISTANCES_IN[0];
        double farthestMeasuredDistance = DISTANCES_IN[lastRow];

        // EXCLUDES: distances closer than anything we measured. We don't guess beyond the table,
        // so use the velocity of the closest row instead of extrapolating to a wild value.
        if (distanceIn <= closestMeasuredDistance) {
            return VELOCITIES_TICKS_PER_SEC[0];
        }

        // EXCLUDES: distances farther than anything we measured. Same idea: use the farthest row's velocity.
        if (distanceIn >= farthestMeasuredDistance) {
            return VELOCITIES_TICKS_PER_SEC[lastRow];
        }

        // Distance is inside the table's range. Find the two rows it sits between and blend them.
        for (int row = 0; row < lastRow; row++) {
            double lowerDistance = DISTANCES_IN[row];
            double upperDistance = DISTANCES_IN[row + 1];

            if (distanceIn <= upperDistance) {
                double lowerVelocity = VELOCITIES_TICKS_PER_SEC[row];
                double upperVelocity = VELOCITIES_TICKS_PER_SEC[row + 1];

                // 0.0 = right at the lower row, 1.0 = right at the upper row
                double fractionBetweenRows = (distanceIn - lowerDistance) / (upperDistance - lowerDistance);

                return lowerVelocity + fractionBetweenRows * (upperVelocity - lowerVelocity);
            }
        }

        // Last resort. Should never be reached (the range checks above cover every case),
        // but if the distances aren't sorted correctly we land here instead of returning garbage.
        return DEFAULT_VELOCITY_TICKS_PER_SEC;
    }
}
