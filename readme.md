# BioBuzz TeamCode

This folder contains the FTC OpModes for the BioBuzz robot. The two main
competition programs are:

- [TeleOpBiobuzz.java](src/main/java/org/firstinspires/ftc/teamcode/TeleOpBiobuzz.java) - driver-controlled mode
- [AutoShoot.java](src/main/java/org/firstinspires/ftc/teamcode/AutoShoot.java) - autonomous shooting and park routine

## Running an OpMode

1. Build and install the Robot Controller app.
2. Connect the robot and confirm all configured hardware is powered and
   detected.
3. On the Driver Station, select the desired OpMode:
   - **TeleOp BioBuzz** for driver control
   - **AutoShoot** for the autonomous routine
4. Initialize the OpMode, wait for the start button, and then press Start.

---

## TeleOp BioBuzz

The TeleOp OpMode provides mecanum driving, intake and elevator control,
shooter velocity control, an arm servo, and optional shooter PIDF tuning.
It starts in robot-centric drive mode.

### Gamepad 1 - Driver

| Control | Action |
|---|---|
| Left stick X | Strafe left/right |
| Left stick Y | Drive forward/backward |
| Right stick X | Rotate left/right |
| Right trigger | Run shooter forward at the target velocity |
| Left trigger | Run shooter in reverse at the target velocity |
| Back | Toggle robot-centric and field-centric drive |
| Start | Reinitialize and reset the IMU heading |
| D-pad Up | Reverse the robot-centric front direction |
| D-pad Left | Reduce shooter target velocity by 25 |
| D-pad Right | Increase shooter target velocity by 25 |
| A | Run the intake motor inward |
| B | Raise elevator and run intake inward |
| Y | Lower elevator and run intake outward |
| X | Toggle the arm servo between its two positions |
| Right bumper | Run intake servos inward |
| Left bumper | Run intake servos outward |

Shooter target velocity is initialized to **1350**. The Driver Station
telemetry reports the target velocity, actual velocity, PIDF coefficients,
drive mode, heading, and arm state.

### Gamepad 2 - Shooter Tuning

| Control | Action |
|---|---|
| D-pad Right | Increase P |
| D-pad Left | Decrease P |
| D-pad Up | Increase F |
| D-pad Down | Decrease F |
| Right bumper | Cycle tuning increment: 10, 1, 0.1, 0.01 |

Tuning changes are applied immediately to the shooter motor encoder velocity
mode. I is fixed at `20`; D is fixed at `0`.

---

## AutoShoot

**AutoShoot** is a timed autonomous routine. It does not use odometry or
path planning for positioning; all motion and mechanism timing is controlled
by elapsed time.

### Autonomous sequence

1. The shooter is set to target velocity `1350` and spins for 3 seconds.
2. The intake servos run inward for 1 second.
3. The elevator runs upward at 30% power for 7 seconds.
4. A 0.2-second reverse pulse is run to clear the mechanism.
5. The elevator runs at full power for 4 seconds.
6. The shooter, elevator, intake, and intake servos stop.
7. The robot waits for 1 second.
8. The robot drives forward at 40% power for 1 second.

The `TestBenchIMU` is initialized, but this specific autonomous routine does
not use the IMU for its movement or turns.

### Timed movement

`move(y, x, r, duration)` applies mecanum wheel powers and stops the drive
motors after the requested duration:

- `y`: forward/backward
- `x`: strafe left/right
- `r`: rotation

The routine currently finishes by calling `move(0.4, 0, 0, 1.0)`.

---

## Hardware Configuration

The names below must match the device names in the FTC Robot Controller
configuration.

### Control Hub

| Name | FTC type | Use |
|---|---|---|
| `leftFront` | DcMotor | Left-front drive |
| `leftBack` | DcMotor | Left-back drive |
| `rightFront` | DcMotor | Right-front drive |
| `rightBack` | DcMotor | Right-back drive |

### Expansion Hub

| Name | FTC type | Use |
|---|---|---|
| `intakeMotor` | DcMotor | Roller/intake |
| `elevatorMotor` | DcMotor | Elevator |
| `shooterMotor` | DcMotorEx | Shooter with encoder velocity control |

### Servos

| Name | FTC type | Use |
|---|---|---|
| `rightIntake` | CRServo | Intake wheel, right side |
| `leftIntake` | CRServo | Intake wheel, left side |
| `armServo` | Servo | Arm position |

The drive motor directions and mechanism directions are configured in
`TeleOpBiobuzz` and repeated in `AutoShoot` so that the mechanisms operate
consistently in both modes.

---

## Before a Match

- Verify the IMU initialization and correct the robot-facing direction.
- Confirm that the intake, elevator, shooter, and arm move in the expected
  directions.
- Test the shooter with the target velocity and tune P/F if necessary.
- Set the robot in its intended autonomous starting position.
- Test `AutoShoot` from the wall or field setup used for the match.
- Because `AutoShoot` is timed, recheck it after changes to floor surface,
  battery charge, or robot weight.

## Troubleshooting

- **Robot moves in the wrong direction:** Check the four motor directions and
  the robot-centric front toggle.
- **Field-centric drive is incorrect:** Reinitialize by pressing Start on
  gamepad 1.
- **Shooter is too fast or too slow:** Adjust the target velocity with
  D-pad Left/Right or tune P and F with gamepad 2.
- **Mechanism is missing or the OpMode fails to initialize:** Confirm that
  every hardware name above exactly matches the Robot Controller
  configuration.
