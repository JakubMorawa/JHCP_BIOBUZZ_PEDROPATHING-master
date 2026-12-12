package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "AutoShoot", group = "Robot")
public class AutoShoot extends LinearOpMode {
    // Control Hub Motors
    private DcMotor leftFront = null;
    private DcMotor leftBack = null;
    private DcMotor rightFront = null;
    private DcMotor rightBack = null;

    // Expansion Hub Motors
    private DcMotor intakeMotor = null;
    private DcMotor elevatorMotor = null;
    private DcMotorEx shooterMotor = null;

    // Servos
    private CRServo rightIntake = null;
    private CRServo leftIntake = null;

    TestBenchIMU bench = new TestBenchIMU();

    private final double FORWARD_SPEED = 1.0;
    private ElapsedTime runtime = new ElapsedTime();

    // Constants for odometry
    final double COUNTS_PER_REV = 1900.0;
    final double WHEEL_DIAMETER_INCHES = 1.88976;
    final double INCHES_PER_COUNT = (Math.PI * WHEEL_DIAMETER_INCHES) / COUNTS_PER_REV;

    // Variables
    private int targetVelocity = 1350;


    // ----------------- Helper Methods -----------------

    /**
     * Movement logic imported from TeleOpBiobuzz
     */
    private void move(double y, double x, double r) {
        double leftFrontPower = y + x - r;
        double leftBackPower = y - x - r;
        double rightFrontPower = y - x + r;
        double rightBackPower = y + x + r;

        double magnitude = 1.0;
        magnitude = Math.max(magnitude, Math.abs(leftFrontPower));
        magnitude = Math.max(magnitude, Math.abs(leftBackPower));
        magnitude = Math.max(magnitude, Math.abs(rightFrontPower));
        magnitude = Math.max(magnitude, Math.abs(rightBackPower));

        leftFront.setPower(leftFrontPower / magnitude);
        leftBack.setPower(leftBackPower / magnitude);
        rightFront.setPower(rightFrontPower / magnitude);
        rightBack.setPower(rightBackPower / magnitude);
    }

    /**
     * Move for a specific duration
     */
    private void move(double y, double x, double r, double duration) {
        move(y, x, r);
        delay(duration);
        stopDriveMotors();
    }

    private void stopDriveMotors() {
        leftFront.setPower(0);
        rightFront.setPower(0);
        leftBack.setPower(0);
        rightBack.setPower(0);
    }

    private void delay(double seconds) {
        runtime.reset();
        while (opModeIsActive() && runtime.seconds() < seconds) {
            // Idle
        }
    }

    // Helper functions for robot mechanisms
    private void setIntakeServos(double power) {
        if (rightIntake != null && leftIntake != null) {
            rightIntake.setPower(-power);
            leftIntake.setPower(power);
        }
    }


    // ----------------- Main Autonomous Routine -----------------

    @Override
    public void runOpMode() {
        // Initialize hardware
        bench.init(hardwareMap);

        rightIntake = hardwareMap.get(CRServo.class, "rightIntake");
        leftIntake = hardwareMap.get(CRServo.class, "leftIntake");

        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");

        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        elevatorMotor = hardwareMap.get(DcMotor.class, "elevatorMotor");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");

        // Set shooter to run using encoder for velocity control
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Set Directions to match TeleOpBiobuzz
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
            // 1. Shooter motor goes to target velocity (1400) for 3 seconds
            shooterMotor.setVelocity(targetVelocity);
            delay(3.0);

            // 2. Activate the intake servos for 1 seconds
            setIntakeServos(1.0);
            delay(1.0);

            // 3. Turn on the elevator for 5 seconds
            elevatorMotor.setPower(0.3);
            delay(7.0);

            //fail safe
            elevatorMotor.setPower(-0.6);
            delay(0.2);

            elevatorMotor.setPower(1);
            delay(4.0);


            // 4. Deactivate all motors
            shooterMotor.setVelocity(0);
            elevatorMotor.setPower(0);
            intakeMotor.setPower(0);
            setIntakeServos(0);
            stopDriveMotors();

            // 5. Wait for a little
            delay(1.0);

            // 6. Move forward only one second
            move(0.4, 0, 0, 1.0);

            telemetry.addData("Status", "Autonomous Complete");
            telemetry.update();
        }
    }
}
