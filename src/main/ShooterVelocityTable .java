package org.firstinspires.ftc.teamcode;
 
/**
 * Maps distance-to-tag (inches) -> shooter velocity (encoder ticks/sec) by linear interpolation.
 *
 * Shooter physics are messy, so this is a measured table instead of a formula.
 * To tune it: park at a distance (read it off the HuskyLens telemetry), find the lowest velocity that
 * scores reliably, and write the pair down. Do that every ~12-24 inches across your shooting range.
 *
 * Keep the rows sorted by distance, smallest first. Outside the table the nearest row is used
 * (no extrapolation), so the shooter never gets a wild value.
 */
public class ShooterVelocityTable {
 
    // TUNE ME: {distance (in), velocity (ticks/sec)}.  These are PLACEHOLDERS, not measured values.
    private static final double[][] POINTS = {
            {24, 1100},
            {48, 1250},
            {72, 1400},
            {96, 1600},
            {120, 1800},
    };
 
    /** Only call with a valid distance (gate on HuskyLensTargeting.hasTarget()). NaN returns the first row. */
    public double getVelocity(double distanceIn) {
        if (Double.isNaN(distanceIn) || distanceIn <= POINTS[0][0]) return POINTS[0][1];
 
        int last = POINTS.length - 1;
        if (distanceIn >= POINTS[last][0]) return POINTS[last][1];
 
        for (int i = 0; i < last; i++) {
            double d0 = POINTS[i][0], d1 = POINTS[i + 1][0];
            if (distanceIn <= d1) {
                double t = (distanceIn - d0) / (d1 - d0);
                return POINTS[i][1] + t * (POINTS[i + 1][1] - POINTS[i][1]);
            }
        }
        return POINTS[last][1];
    }
}
