package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "AutoSimple", group = "Robot")
public class AutoSimple extends LinearOpMode {
    // Control Hub Drive Motors
    private DcMotor leftFront = null;
    private DcMotor leftBack = null;
    private DcMotor rightFront = null;
    private DcMotor rightBack = null;

    // Expansion Hub Mechanism Motors
    private DcMotor intakeMotor = null;
    private DcMotor elevatorMotor = null;
    private DcMotorEx shooterMotor = null;

    // Servos
    private CRServo rightIntake = null;
    private CRServo leftIntake = null;

    private TestBenchIMU imu = new TestBenchIMU();
    private final ElapsedTime runtime = new ElapsedTime();

    // Configuration Settings (Synced with TeleOpBiobuzz)
    private double elevatorPower = 0.75;
    private int targetVelocity = 1200;
    
    // PIDF Parameters
    private double pParameter = 100;
    private double iParameter = 1;
    private double fParameter = 17;

    // Constants for odometry (if needed for future use)
    final double COUNTS_PER_REV = 1900.0;
    final double WHEEL_DIAMETER_INCHES = 1.88976;
    final double INCHES_PER_COUNT = (Math.PI * WHEEL_DIAMETER_INCHES) / COUNTS_PER_REV;


    // ----------------- Helper Methods -----------------

    /**
     * Core Mecanum movement math.
     * @param forward  Forward/Backward power
     * @param strafe   Left/Right strafe power
     * @param rotation Clockwise/Counter-clockwise rotation power
     */
    private void applyDrivePowers(double forward, double strafe, double rotation) {
        double leftFrontPower  = forward + strafe - rotation;
        double leftBackPower   = forward - strafe - rotation;
        double rightFrontPower = forward - strafe + rotation;
        double rightBackPower  = forward + strafe + rotation;

        // Normalization to ensure no power exceeds 1.0
        double maxPower = Math.max(1.0, Math.abs(leftFrontPower));
        maxPower = Math.max(maxPower, Math.abs(leftBackPower));
        maxPower = Math.max(maxPower, Math.abs(rightFrontPower));
        maxPower = Math.max(maxPower, Math.abs(rightBackPower));

        leftFront.setPower(leftFrontPower / maxPower);
        leftBack.setPower(leftBackPower / maxPower);
        rightFront.setPower(rightFrontPower / maxPower);
        rightBack.setPower(rightBackPower / maxPower);
    }

    /**
     * Move for a specific duration.
     */
    private void move(double forward, double strafe, double rotation, double duration) {
        applyDrivePowers(forward, strafe, rotation);
        delay(duration);
        stopDriveMotors();
    }

    private void stopDriveMotors() {
        leftFront.setPower(0);
        rightFront.setPower(0);
        leftBack.setPower(0);
        rightBack.setPower(0);
    }

    /**
     * Precise delay that yields CPU and prevents "Empty body" warnings.
     */
    private void delay(double seconds) {
        runtime.reset();
        while (opModeIsActive() && runtime.seconds() < seconds) {
            idle(); // Yields CPU to other threads
        }
    }

    // Mechanism Helpers
    private void setElevatorPower(double power) {
        elevatorMotor.setPower(power);
    }

    private void setShooterVelocity(int velocity) {
        shooterMotor.setVelocity(velocity);
    }

    private void setIntakeServos(double power) {
        if (rightIntake != null && leftIntake != null) {
            rightIntake.setPower(-power);
            leftIntake.setPower(power);
        }
    }

    public void applyShooterPIDF() {
        PIDFCoefficients pidf = new PIDFCoefficients(pParameter, iParameter, 0.0, fParameter);
        shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
    }


    // ----------------- Main Autonomous Routine -----------------

    @Override
    public void runOpMode() {
        // Initialize Hardware
        imu.init(hardwareMap);

        rightIntake = hardwareMap.get(CRServo.class, "rightIntake");
        leftIntake  = hardwareMap.get(CRServo.class, "leftIntake");

        leftFront  = hardwareMap.get(DcMotor.class, "leftFront");
        leftBack   = hardwareMap.get(DcMotor.class, "leftBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack  = hardwareMap.get(DcMotor.class, "rightBack");

        intakeMotor   = hardwareMap.get(DcMotor.class, "intakeMotor");
        elevatorMotor = hardwareMap.get(DcMotor.class, "elevatorMotor");
        shooterMotor  = hardwareMap.get(DcMotorEx.class, "shooterMotor");

        // Set drive motors to BRAKE for better control
        DcMotor[] driveMotors = {leftFront, leftBack, rightFront, rightBack};
        for (DcMotor motor : driveMotors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Shooter Setup
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        applyShooterPIDF();

        // Motor Directions
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD);

        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        elevatorMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addData("Status", "Initialized and Ready");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            // --- START OF AUTO SEQUENCE ---

            // 1. Turn on mechanisms (Shooter, Elevator, Feed Servos)
//            setShooterVelocity(targetVelocity);
//            setElevatorPower(elevatorPower);
//            delay(2.0); // Wait for shooter to spin up
//
//            setIntakeServos(1.0); // Feed the shooter
//            delay(3.0); // Run for 3 seconds
//
//            // 2. Turn off all mechanisms
//            shooterMotor.setPower(0);
//            setElevatorPower(0);
//            intakeMotor.setPower(0);
//            setIntakeServos(0);

            // 3. Drive Maneuvers
            // Forward
            move(0.5, 0, 0, 1.0);
            // Strafe Right
            move(0, 0.5, 0, 1.0);
            // Backward
            move(-0.5, 0, 0, 1.0);

            telemetry.addData("Status", "Autonomous Complete");
            telemetry.update();
        }
    }
}
