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
 * - D-Pad Down: Toggle AUTO shooter velocity from HuskyLens distance
 * - D-Pad Left/Right: Adjust Shooter Velocity (-/+ 25). In AUTO mode this adjusts a trim on top of the auto value.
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
@TeleOp(name = "HuskyLensTest", group = "Test")
public class HuskyLensTest extends LinearOpMode {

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

    // HUSKY: vision targeting + distance->velocity table
    private final HuskyLensTargeting tag = new HuskyLensTargeting();
    private final ShooterVelocityTable velocityTable = new ShooterVelocityTable();

    // --- Settings & Toggles ---
    private final double elevatorPower = 0.75;
    private int targetVelocity = 1350;      // manual velocity
    private boolean autoVelocity = false;   // HUSKY: use HuskyLens distance to pick velocity
    private int autoTrim = 0;               // HUSKY: driver fine-tune added on top of the auto value
    private double activeVelocity = 0;      // whatever velocity is actually commanded this loop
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

        // HUSKY: device name must match your robot configuration
        tag.init(hardwareMap, "huskylens");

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
        telemetry.addData("HuskyLens", tag.isConnected() ? "Connected" : "NOT FOUND");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double strafe = gamepad1.left_stick_x;
            double forward = gamepad1.left_stick_y;
            double turn = gamepad1.right_stick_x;

            // HUSKY: read the camera once per loop (internally rate-limited)
            double heading = imu.getHeading();
            tag.update(heading);

            // Toggle Field-Centric Mode (Back Button)
            if (gamepad1.backWasPressed()) {
                isFieldCentric = !isFieldCentric;
            }

            // Reset IMU heading (Start Button)
            if (gamepad1.startWasPressed()) {
                imu.init(hardwareMap); 
                tag.resetHeadingMemory(); // HUSKY: stored tag heading was in the old IMU frame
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

            // --- SHOOTER VELOCITY SELECTION ---
            // HUSKY: toggle auto mode
            if (gamepad1.dpadDownWasPressed()) {
                autoVelocity = !autoVelocity;
            }

            // Adjust target velocity (manual value, or the trim while in auto mode)
            if (gamepad1.dpadLeftWasPressed()) {
                if (autoVelocity) autoTrim -= 25; else targetVelocity -= 25;
            }
            if (gamepad1.dpadRightWasPressed()) {
                if (autoVelocity) autoTrim += 25; else targetVelocity += 25;
            }

            // HUSKY: auto mode uses the tag distance; if the tag is lost it falls back to the manual value
            if (autoVelocity && tag.hasTarget()) {
                activeVelocity = velocityTable.getVelocity(tag.getDistanceIn()) + autoTrim;
            } else {
                activeVelocity = targetVelocity;
            }

            // --- SHOOTER (Triggers) ---
            if (gamepad1.right_trigger > 0.1) {
                shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
                shooterMotor.setVelocity(activeVelocity);
            } else if (gamepad1.left_trigger > 0.1) {
                shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
                shooterMotor.setVelocity(activeVelocity);
            } else {
                shooterMotor.setPower(0);
            }

            // --- TURRET (future) ---
            // When you add a turret, command it with this. Robot-relative degrees, + = clockwise (right),
            // NaN until the tag has been seen once. It keeps updating from the IMU if the tag leaves view.
            //   double turretAngleDeg = tag.getTurretAngleDeg(heading);
            //   if (!Double.isNaN(turretAngleDeg)) { /* turn that into turret motor/servo target */ }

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
            packet.put("Target Velocity", activeVelocity);
            packet.put("Current Velocity", shooterMotor.getVelocity());
            packet.put("Tag Distance (in)", tag.getDistanceIn());
            packet.put("Tag Bearing (deg)", tag.getBearingDeg());
            packet.put("Turret Target (deg)", tag.getTurretAngleDeg(heading));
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
        double heading = imu.getHeading();

        telemetry.addData("Drive Mode", isFieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
        telemetry.addData("Movement", "%.2f, %.2f, %.2f", gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
        telemetry.addLine("--- Shooter ---");
        telemetry.addData("Vel (Target/Actual)", "%.0f / %.1f", activeVelocity, shooterMotor.getVelocity());
        telemetry.addData("Velocity Mode", autoVelocity ? ("AUTO (trim " + autoTrim + ")") : "MANUAL");
        telemetry.addData("PIDF", "P:%.1f I:%.1f F:%.1f", pCoeff, iCoeff, fCoeff);
        telemetry.addData("Tuning Increment", tuningSteps[stepIndex]);
        telemetry.addLine("--- HuskyLens ---");
        telemetry.addData("Tag", !tag.isConnected() ? "NOT CONNECTED"
                : tag.isVisibleNow() ? "VISIBLE"
                : tag.hasTarget() ? "holding last" : "none");
        telemetry.addData("Distance (in)", "%.1f", tag.getDistanceIn());
        telemetry.addData("Bearing (deg, +right)", "%.1f", tag.getBearingDeg());
        telemetry.addData("Turret target (deg, +right)", "%.1f", tag.getTurretAngleDeg(heading));
        telemetry.addLine("--- Drive ---");
        telemetry.addData("Heading", "%.2f", heading);
        telemetry.addData("arm down", gamepad1.x);
        telemetry.update();
    }

    public void applyShooterPIDF() {
        PIDFCoefficients PIDF = new PIDFCoefficients(pCoeff, iCoeff, 0.0, fCoeff);
        shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, PIDF);
    }
}
