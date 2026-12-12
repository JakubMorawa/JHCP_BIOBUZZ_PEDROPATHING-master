package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.dashboard.FtcDashboard;

/**
 * TeleOp Controls for BioBuzz:
 *
 * Gamepad 1 (Driver):
 * - Left Stick: Strafe (X) and Forward/Backward (Y)
 * - Right Stick: Rotation (X)
 * - Left Trigger (Hold): Precision Mode (40% Speed) AND Shooter Reverse
 * - Right Trigger (Hold): Shooter Forward (target velocity)
 * - Back Button: Toggle Field-Centric vs Robot-Centric
 * - Start Button: Reset IMU Heading (sets current front as "forward")
 * - D-Pad Up: Flip Robot Front (Robot-Centric mode only)
 * - D-Pad Left/Right: Adjust Shooter Velocity (-/+ 50)
 * - A Button: Intake Motor IN
 * - B Button: Elevator UP + Intake Motor IN
 * - Y Button: Elevator DOWN + Intake Motor OUT
 * - Right Bumper: Intake Servos IN
 * - Left Bumper: Intake Servos OUT
 *
 * Gamepad 2 (Tuning):
 * - D-Pad Right/Left: Adjust P (+/-)
 * - D-Pad Up/Down: Adjust F (+/-)
 * - Right Bumper: Cycle Increment (10, 1, 0.1, 0.01)
 * - A Button: Apply/Save PIDF values
 */
@Config
@TeleOp(name = "TeleOp BioBuzz", group = "Test")
public class TeleOpBiobuzz extends LinearOpMode {

    // Hardware components
    TestBenchIMU imu = new TestBenchIMU();
    private CRServo rightIntake = null;
    private CRServo leftIntake = null;

    private Servo armServo = null;
    
    // Control hub drive motors
    private DcMotor leftFront;
    private DcMotor leftBack;
    private DcMotor rightFront;
    private DcMotor rightBack;
    
    // Expansion hub mechanism motors
    private DcMotor intakeMotor;
    private DcMotor elevatorMotor;
    private DcMotorEx shooterMotor;

    // --- Settings & Toggles ---
    private final double elevatorPower = 0.75;
    private int targetVelocity = 1350;
    private int driveInversion = -1; // Toggles front/back for robot-centric
    
    // Default to Robot-Centric (false). Change to true if you prefer Field-Centric at start.
    private boolean isFieldCentric = false;

    private boolean lastXState = false;
    private boolean armDown = false;
    private double speedMultiplier = 1.0;
    
    // --- PIDF Tuning Variables ---
    public static double pCoeff = 150, iCoeff = 20, fCoeff = -6;
    private final double[] tuningSteps = {10, 1, 0.1, 0.01};
    private int stepIndex = 0;

    @Override
    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        imu.init(hardwareMap);
        rightIntake = hardwareMap.get(CRServo.class, "rightIntake");
        leftIntake = hardwareMap.get(CRServo.class, "leftIntake");
        armServo = hardwareMap.get(Servo.class, "armServo");

        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        elevatorMotor = hardwareMap.get(DcMotor.class, "elevatorMotor");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");

        // Set drive motors to BRAKE for crisp stopping
        setDriveZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        applyShooterPIDF();

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD);
        
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        elevatorMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addData("Status", "Initialized. Robot-Centric Active.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double strafe = gamepad1.left_stick_x;
            double forward = gamepad1.left_stick_y;
            double turn = gamepad1.right_stick_x;

            // Toggle Field-Centric Mode (Back Button)
            if (gamepad1.backWasPressed()) {
                isFieldCentric = !isFieldCentric;
            }

            // Reset IMU heading (Start Button)
            if (gamepad1.startWasPressed()) {
                imu.init(hardwareMap); 
            }

            if (isFieldCentric) {
                driveFieldCentric(forward, strafe, turn);
            } else {
                // Robot-Centric uses the driveInversion toggle
                applyDrivePowers(forward * driveInversion, strafe * driveInversion, turn);
            }

            // Reverse Robot Front (Robot-Centric only)
            if (gamepad1.dpadUpWasPressed()) {
                driveInversion *= -1;
            }

            // --- 2. MECHANISMS (Elevator & Intake) ---
            if (gamepad1.b) {
                elevatorMotor.setPower(elevatorPower);
                intakeMotor.setPower(1.0);
            } else if (gamepad1.y) {
                elevatorMotor.setPower(-elevatorPower);
                intakeMotor.setPower(-1.0);
            } else if (gamepad1.a) {
                intakeMotor.setPower(1.0);
                elevatorMotor.setPower(0);
            } else {
                elevatorMotor.setPower(0);
                intakeMotor.setPower(0);
            }

            // ARM SERVO (x)
            if(gamepad1.xWasPressed()){
                armDown = !armDown;
            }
            if(armDown){
                armServo.setPosition(0.70);
            }else{
                armServo.setPosition(1.2);
            }


            // --- SHOOTER (Triggers) ---
            if (gamepad1.right_trigger > 0.1) {
                shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
                shooterMotor.setVelocity(targetVelocity);
            } else if (gamepad1.left_trigger > 0.1) {
                shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
                shooterMotor.setVelocity(targetVelocity);
            } else {
                shooterMotor.setPower(0);
            }

            // Adjust target velocity
            if (gamepad1.dpadLeftWasPressed()) targetVelocity -= 25;
            if (gamepad1.dpadRightWasPressed()) targetVelocity += 25;

            // --- 4. INTAKE SERVOS (Bumpers) ---
            if (gamepad1.right_bumper) {
                rightIntake.setPower(-1);
                leftIntake.setPower(1);
            } else if (gamepad1.left_bumper) {
                rightIntake.setPower(1);
                leftIntake.setPower(-1);
            } else {
                rightIntake.setPower(0);
                leftIntake.setPower(0);
            }

            // --- 5. PIDF TUNING (Gamepad 2) ---
            handlePIDFTuning();

            // --- 6. TELEMETRY ---
            updateTelemetry();

            TelemetryPacket packet = new TelemetryPacket();
            packet.put("Target Velocity", targetVelocity);
            packet.put("Current Velocity", shooterMotor.getVelocity());
            dashboard.sendTelemetryPacket(packet);
        }
    }

    /**
     * Sets the ZeroPowerBehavior for all drive motors.
     */
    private void setDriveZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        DcMotor[] driveMotors = {leftFront, leftBack, rightFront, rightBack};
        for (DcMotor motor : driveMotors) {
            motor.setZeroPowerBehavior(behavior);
        }
    }

    /**
     * Field-Centric drive logic.
     * Rotates joystick vector so Forward is always relative to the field.
     */
    private void driveFieldCentric(double y, double x, double r) {
        double botHeading = Math.toRadians(-imu.getHeading());

        // Rotate movement vector by robot heading
        double rotX = x * Math.cos(botHeading) - y * Math.sin(botHeading);
        double rotY = x * Math.sin(botHeading) + y * Math.cos(botHeading);

        applyDrivePowers(rotY, rotX, r);
    }

    /**
     * Standard Mecanum drive power application.
     */
    private void applyDrivePowers(double y, double x, double r) {
        double leftFrontPower = (y + x - r) * speedMultiplier;
        double leftBackPower = (y - x - r) * speedMultiplier;
        double rightFrontPower = (y - x + r) * speedMultiplier;
        double rightBackPower = (y + x + r) * speedMultiplier;

        // Normalize powers
        double maxPower = Math.max(1.0, Math.abs(leftFrontPower));
        maxPower = Math.max(maxPower, Math.abs(leftBackPower));
        maxPower = Math.max(maxPower, Math.abs(rightFrontPower));
        maxPower = Math.max(maxPower, Math.abs(rightBackPower));

        leftFront.setPower(leftFrontPower / maxPower);
        leftBack.setPower(leftBackPower / maxPower);
        rightFront.setPower(rightFrontPower / maxPower);
        rightBack.setPower(rightBackPower / maxPower);
    }

    private void handlePIDFTuning() {
        double change = tuningSteps[stepIndex];
        if (gamepad2.dpadRightWasPressed()) pCoeff += change;
        if (gamepad2.dpadLeftWasPressed())  pCoeff -= change;
        if (gamepad2.dpadUpWasPressed())    fCoeff += change;
        if (gamepad2.dpadDownWasPressed())  fCoeff -= change;
        
        if (gamepad2.rightBumperWasPressed()) {
            stepIndex = (stepIndex + 1) % tuningSteps.length;
        }
        
        applyShooterPIDF();
    }

    private void updateTelemetry() {
        telemetry.addData("Drive Mode", isFieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
        telemetry.addData("Movement", "%.2f, %.2f, %.2f", gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
        telemetry.addLine("--- Shooter ---");
        telemetry.addData("Vel (Target/Actual)", "%d / %.1f", targetVelocity, shooterMotor.getVelocity());
        telemetry.addData("PIDF", "P:%.1f I:%.1f F:%.1f", pCoeff, iCoeff, fCoeff);
        telemetry.addData("Tuning Increment", tuningSteps[stepIndex]);
        telemetry.addLine("--- Drive ---");
        telemetry.addData("Heading", "%.2f", imu.getHeading());
        telemetry.addData("arm down", gamepad1.x);
        telemetry.update();
    }

    public void applyShooterPIDF() {
        PIDFCoefficients PIDF = new PIDFCoefficients(pCoeff, iCoeff, 0.0, fCoeff);
        shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, PIDF);
    }
}
