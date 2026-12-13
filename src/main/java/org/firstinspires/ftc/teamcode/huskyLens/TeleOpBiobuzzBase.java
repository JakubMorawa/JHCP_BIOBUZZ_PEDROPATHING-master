package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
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
 * Shared TeleOp. TeleOp Blue / TeleOp Red only change the alliance (which hive tags count).
 *
 * Gamepad 1 (Driver):
 * - Left Stick: Strafe + Forward/Back
 * - Right Stick: Rotate
 * - Right Trigger (Hold): Shooter forward
 * - Left Trigger (Hold): Shooter reverse
 * - Back: Field-Centric / Robot-Centric
 * - Start: Reset IMU heading
 * - D-Pad Up: Flip robot front (Robot-Centric only)
 * - D-Pad Down: Auto shooter velocity from HuskyLens distance ON/OFF
 * - D-Pad Left/Right: Velocity -/+ 25 (in auto mode: trim)
 * - A: Intake motor IN
 * - B: Elevator UP + Intake motor IN
 * - Y: Elevator DOWN + Intake motor OUT
 * - X: Arm servo toggle
 * - Right/Left Bumper: Intake servos IN/OUT
 *
 * FEED LOCK: while Right Trigger is held and shooter speed is more than
 * SHOOTER_SPEED_TOLERANCE away from target, elevator + intake servos + arm servo do nothing.
 * Let go of the trigger to get them back.
 *
 * Gamepad 2 (Tuning):
 * - D-Pad Right/Left: P +/-      D-Pad Up/Down: F +/-
 * - Right Bumper: change step size (10, 1, 0.1, 0.01)
 * - Left Bumper: choose hive cell (AUTO / AUDIENCE / SCORING)
 */
@Config
public abstract class TeleOpBiobuzzBase extends LinearOpMode {

    protected abstract HuskyLensTargeting.Alliance getAlliance();

    // ---------- Tunables ----------
    public static double SHOOTER_SPEED_TOLERANCE = 50;   // ticks/sec. Feed only inside this window.
    public static double ARM_DOWN_POSITION = 0.70;
    public static double ARM_UP_POSITION = 1.0;          // servo max is 1.0 (old code used 1.2)
    public static double pCoeff = 150, iCoeff = 20, fCoeff = -6;

    // ---------- Hardware ----------
    private final TestBenchIMU imu = new TestBenchIMU();
    private final HuskyLensTargeting tag = new HuskyLensTargeting();
    private final ShooterVelocityTable velocityTable = new ShooterVelocityTable();

    private CRServo rightIntake = null;
    private CRServo leftIntake = null;
    private Servo armServo = null;

    private DcMotor leftFront;
    private DcMotor leftBack;
    private DcMotor rightFront;
    private DcMotor rightBack;

    private DcMotor intakeMotor;
    private DcMotor elevatorMotor;
    private DcMotorEx shooterMotor;

    // ---------- State ----------
    private final double elevatorPower = 0.75;
    private int manualVelocity = 1350;
    private boolean autoVelocity = false;
    private int autoVelocityTrim = 0;
    private double activeVelocity = 0;       // velocity we are commanding this loop

    private boolean firingForward = false;
    private boolean feedBlocked = false;     // true = shooter too slow, feed is locked
    private double shooterSpeedError = 0;

    private int driveInversion = -1;
    private boolean isFieldCentric = false;
    private boolean armDown = false;
    private final double speedMultiplier = 1.0;

    private final double[] tuningSteps = {10, 1, 0.1, 0.01};
    private int stepIndex = 0;
    private double lastAppliedP = Double.NaN, lastAppliedI = Double.NaN, lastAppliedF = Double.NaN;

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

        tag.init(hardwareMap, "huskylens", getAlliance());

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

        telemetry.addData("Alliance", getAlliance());
        telemetry.addData("HuskyLens", tag.isConnected() ? "Connected" : "NOT FOUND");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double strafe = gamepad1.left_stick_x;
            double forward = gamepad1.left_stick_y;
            double turn = gamepad1.right_stick_x;

            double heading = imu.getHeading();
            tag.update(heading);
            if (gamepad2.leftBumperWasPressed()) {
                tag.cycleTargetCell();
            }

            // ---------- DRIVE ----------
            if (gamepad1.backWasPressed()) {
                isFieldCentric = !isFieldCentric;
            }
            if (gamepad1.startWasPressed()) {
                imu.init(hardwareMap);
                tag.resetHeadingMemory();   // old tag heading was in the old IMU frame
            }
            if (isFieldCentric) {
                driveFieldCentric(forward, strafe, turn);
            } else {
                applyDrivePowers(forward * driveInversion, strafe * driveInversion, turn);
            }
            if (gamepad1.dpadUpWasPressed()) {
                driveInversion *= -1;
            }

            // ---------- SHOOTER VELOCITY ----------
            if (gamepad1.dpadDownWasPressed()) {
                autoVelocity = !autoVelocity;
            }
            if (gamepad1.dpadLeftWasPressed()) {
                if (autoVelocity) autoVelocityTrim -= 25; else manualVelocity -= 25;
            }
            if (gamepad1.dpadRightWasPressed()) {
                if (autoVelocity) autoVelocityTrim += 25; else manualVelocity += 25;
            }

            // Auto mode needs a hive in view. No hive = use manual velocity.
            if (autoVelocity && tag.hasTarget()) {
                activeVelocity = velocityTable.getVelocity(tag.getDistanceIn()) + autoVelocityTrim;
            } else {
                activeVelocity = manualVelocity;
            }

            firingForward = gamepad1.right_trigger > 0.1;
            if (firingForward) {
                shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
                shooterMotor.setVelocity(activeVelocity);
            } else if (gamepad1.left_trigger > 0.1) {
                shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
                shooterMotor.setVelocity(activeVelocity);
            } else {
                shooterMotor.setPower(0);
            }

            // ---------- FEED LOCK ----------
            // Firing and speed is off target by more than the tolerance -> block feeding.
            shooterSpeedError = Math.abs(Math.abs(shooterMotor.getVelocity()) - Math.abs(activeVelocity));
            feedBlocked = firingForward && shooterSpeedError > SHOOTER_SPEED_TOLERANCE;

            // ---------- ELEVATOR + INTAKE MOTOR ----------
            double elevatorCommand = 0;
            double intakeCommand = 0;
            if (gamepad1.b) {
                elevatorCommand = elevatorPower;
                intakeCommand = 1.0;
            } else if (gamepad1.y) {
                elevatorCommand = -elevatorPower;
                intakeCommand = -1.0;
            } else if (gamepad1.a) {
                intakeCommand = 1.0;
            }
            if (feedBlocked) {
                elevatorCommand = 0;
            }
            elevatorMotor.setPower(elevatorCommand);
            intakeMotor.setPower(intakeCommand);

            // ---------- INTAKE SERVOS ----------
            double intakeServoCommand = 0;
            if (gamepad1.right_bumper) {
                intakeServoCommand = 1;
            } else if (gamepad1.left_bumper) {
                intakeServoCommand = -1;
            }
            if (feedBlocked) {
                intakeServoCommand = 0;
            }
            rightIntake.setPower(-intakeServoCommand);
            leftIntake.setPower(intakeServoCommand);

            // ---------- ARM SERVO ----------
            // While locked: X press is ignored and the arm stays where it is.
            if (gamepad1.xWasPressed() && !feedBlocked) {
                armDown = !armDown;
            }
            if (!feedBlocked) {
                armServo.setPosition(armDown ? ARM_DOWN_POSITION : ARM_UP_POSITION);
            }

            // ---------- TUNING + TELEMETRY ----------
            handlePIDFTuning();
            updateTelemetry(heading);

            // Turret later: tag.getTurretAngleDeg(heading) = angle to turn turret (+ = right, NaN until hive seen)

            TelemetryPacket packet = new TelemetryPacket();
            packet.put("Target Velocity", activeVelocity);
            packet.put("Current Velocity", shooterMotor.getVelocity());
            packet.put("Feed Blocked", feedBlocked);
            packet.put("Hive Distance (in)", tag.getDistanceIn());
            packet.put("Hive Bearing (deg)", tag.getBearingDeg());
            packet.put("Turret Target (deg)", tag.getTurretAngleDeg(heading));
            dashboard.sendTelemetryPacket(packet);
        }
    }

    private void setDriveZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        DcMotor[] driveMotors = {leftFront, leftBack, rightFront, rightBack};
        for (DcMotor motor : driveMotors) {
            motor.setZeroPowerBehavior(behavior);
        }
    }

    private void driveFieldCentric(double y, double x, double r) {
        double botHeading = Math.toRadians(-imu.getHeading());

        // Rotate stick direction by robot heading
        double rotX = x * Math.cos(botHeading) - y * Math.sin(botHeading);
        double rotY = x * Math.sin(botHeading) + y * Math.cos(botHeading);

        applyDrivePowers(rotY, rotX, r);
    }

    private void applyDrivePowers(double y, double x, double r) {
        double leftFrontPower = (y + x - r) * speedMultiplier;
        double leftBackPower = (y - x - r) * speedMultiplier;
        double rightFrontPower = (y - x + r) * speedMultiplier;
        double rightBackPower = (y + x + r) * speedMultiplier;

        // Scale down if any power is over 1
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

    // Only sends to the hub when a value actually changed (saves loop time).
    private void applyShooterPIDF() {
        if (pCoeff == lastAppliedP && iCoeff == lastAppliedI && fCoeff == lastAppliedF) return;
        PIDFCoefficients pidf = new PIDFCoefficients(pCoeff, iCoeff, 0.0, fCoeff);
        shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        lastAppliedP = pCoeff;
        lastAppliedI = iCoeff;
        lastAppliedF = fCoeff;
    }

    private void updateTelemetry(double heading) {
        telemetry.addData("Alliance", getAlliance());
        telemetry.addData("Drive Mode", isFieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
        telemetry.addLine("--- Shooter ---");
        telemetry.addData("Speed (target / actual)", "%.0f / %.0f", activeVelocity, shooterMotor.getVelocity());
        telemetry.addData("Velocity Mode", autoVelocity ? ("AUTO (trim " + autoVelocityTrim + ")") : "MANUAL");
        telemetry.addData("Feed", !firingForward ? "free"
                : feedBlocked ? ("LOCKED - speed off by " + (int) shooterSpeedError) : "READY");
        telemetry.addData("PIDF", "P:%.1f I:%.1f F:%.1f  step %.2f", pCoeff, iCoeff, fCoeff, tuningSteps[stepIndex]);
        telemetry.addLine("--- HuskyLens ---");
        telemetry.addData("Hive", !tag.isConnected() ? "NOT CONNECTED"
                : tag.isSeenInLastRead() ? "SEEN"
                : tag.hasTarget() ? "holding last" : "none");
        telemetry.addData("Target cell", tag.getTargetLabel());
        telemetry.addData("Tracking / tags used", "%s / %d", tag.getTrackedLabel(), tag.getTagsSeen());
        telemetry.addData("Distance (in)", "%.1f", tag.getDistanceIn());
        telemetry.addData("Bearing (deg, +right)", "%.1f", tag.getBearingDeg());
        telemetry.addData("Turret target (deg, +right)", "%.1f", tag.getTurretAngleDeg(heading));
        telemetry.addData("Heading", "%.2f", heading);
        telemetry.addData("Arm down", armDown);
        telemetry.update();
    }
}
