package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Shared Auto. Stand still, find the hive, shoot. NO DRIVING.
 * Auto Blue / Auto Red only change the alliance (which hive tags count).
 *
 * 1) Look for the hive tags (shooter warms up at default speed).
 * 2) Set shooter speed from hive distance (no hive seen = default speed).
 * 3) Wait for shooter speed. 4) Feed balls. Feeding pauses if shooter speed drops.
 *
 * Before pressing START, the screen shows if the hive is seen. Check it.
 */
@Config
public abstract class AutoBiobuzzBase extends LinearOpMode {

    protected abstract HuskyLensTargeting.Alliance getAlliance();

    public static double TAG_WAIT_SEC = 2.0;         // max time spent looking for the hive
    public static double TAG_SETTLE_SEC = 0.4;       // keep reading this long after first sighting
    public static double SPINUP_TIMEOUT_SEC = 4.0;   // max wait for shooter speed (then feed anyway)
    public static double FEED_TIME_SEC = 6.0;        // how long we feed balls
    public static double VELOCITY_TRIM = 0;          // + faster, - slower

    private static final double ELEVATOR_POWER = 0.75;

    @Override
    public void runOpMode() {
        HuskyLensTargeting tag = new HuskyLensTargeting();
        ShooterVelocityTable velocityTable = new ShooterVelocityTable();

        DcMotorEx shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        DcMotor elevatorMotor = hardwareMap.get(DcMotor.class, "elevatorMotor");
        DcMotor intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");

        tag.init(hardwareMap, "huskylens", getAlliance());

        // Same motor setup as TeleOp (PIDF comes from TeleOp so you tune it once)
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(TeleOpBiobuzzBase.pCoeff, TeleOpBiobuzzBase.iCoeff, 0.0, TeleOpBiobuzzBase.fCoeff));
        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        elevatorMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        // ---------- BEFORE START: show what the camera sees ----------
        while (opModeInInit()) {
            tag.update(0);   // no turret in auto, heading not needed
            telemetry.addData("Alliance", getAlliance());
            telemetry.addData("HuskyLens", tag.isConnected() ? "Connected" : "NOT FOUND");
            telemetry.addData("Hive seen", tag.hasTarget() ? "YES" : "NO");
            telemetry.addData("Tags used", tag.getTagsSeen());
            telemetry.addData("Distance (in)", "%.1f", tag.getDistanceIn());
            telemetry.update();
        }
        if (isStopRequested()) return;

        ElapsedTime timer = new ElapsedTime();

        // ---------- 1) LOOK FOR HIVE ----------
        shooterMotor.setVelocity(ShooterVelocityTable.DEFAULT_VELOCITY_TICKS_PER_SEC);
        double firstSeenSec = -1;
        while (opModeIsActive() && timer.seconds() < TAG_WAIT_SEC) {
            tag.update(0);
            if (firstSeenSec < 0 && tag.hasTarget()) {
                firstSeenSec = timer.seconds();
            }
            if (firstSeenSec >= 0 && timer.seconds() - firstSeenSec >= TAG_SETTLE_SEC) {
                break;
            }
            idle();
        }

        // ---------- 2) PICK SHOOTER SPEED (locked for the whole shot) ----------
        double shotVelocity = tag.hasTarget()
                ? velocityTable.getVelocity(tag.getDistanceIn()) + VELOCITY_TRIM
                : ShooterVelocityTable.DEFAULT_VELOCITY_TICKS_PER_SEC;
        shooterMotor.setVelocity(shotVelocity);

        telemetry.addData("Hive seen", tag.hasTarget() ? "YES" : "NO - default speed");
        telemetry.addData("Distance (in)", "%.1f", tag.getDistanceIn());
        telemetry.addData("Shot velocity", "%.0f", shotVelocity);
        telemetry.update();

        // ---------- 3) WAIT FOR SPEED ----------
        timer.reset();
        while (opModeIsActive() && timer.seconds() < SPINUP_TIMEOUT_SEC && !shooterAtSpeed(shooterMotor, shotVelocity)) {
            idle();
        }

        // ---------- 4) FEED ----------
        timer.reset();
        while (opModeIsActive() && timer.seconds() < FEED_TIME_SEC) {
            // Elevator only runs while shooter is at speed
            elevatorMotor.setPower(shooterAtSpeed(shooterMotor, shotVelocity) ? ELEVATOR_POWER : 0);
            intakeMotor.setPower(1.0);
            idle();
        }

        shooterMotor.setPower(0);
        elevatorMotor.setPower(0);
        intakeMotor.setPower(0);
    }

    private boolean shooterAtSpeed(DcMotorEx shooterMotor, double targetVelocity) {
        double error = Math.abs(Math.abs(shooterMotor.getVelocity()) - Math.abs(targetVelocity));
        return error <= TeleOpBiobuzzBase.SHOOTER_SPEED_TOLERANCE;
    }
}
