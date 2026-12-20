package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Hardware setup class for the robot.
 * <p>
 * Configuration Tree Motor Names:
 * - frontRight : NeverRest 20 Gearmotor
 * - frontLeft  : NeverRest 20 Gearmotor
 * - backRight   : NeverRest 20 Gearmotor
 * - backLeft    : NeverRest 20 Gearmotor
 * <p>
 * This class can be initialized and reused by both TeleOp (now) and Autonomous (later) OpModes.
 */
public class RobotHardware {

    /* Declare Motor Objects */
    public DcMotor frontRight = null;
    public DcMotor frontLeft  = null;
    public DcMotor backRight  = null;
    public DcMotor backLeft   = null;

    /* Constants for NeverRest 20 Motors (useful for Autonomous encoder calculations) */
    public static final double NEVERREST_20_TICKS_PER_REV = 537.6; // Encoder ticks per revolution for NeverRest 20

    /* Local reference to HardwareMap */
    private HardwareMap hwMap = null;

    /**
     * Default Constructor
     */
    public RobotHardware() {
    }

    /**
     * Initialize standard Hardware interfaces.
     * Call this method ONCE in the OpMode's init() or runOpMode() method.
     *
     * @param ahwMap Reference to the calling OpMode's HardwareMap
     */
    public void init(HardwareMap ahwMap) {
        // Save reference to Hardware map
        hwMap = ahwMap;

        // Define and Initialize Motors using the exact configuration tree names
        frontRight = hwMap.get(DcMotor.class, "frontRight");
        frontLeft  = hwMap.get(DcMotor.class, "frontLeft");
        backRight  = hwMap.get(DcMotor.class, "backRight");
        backLeft   = hwMap.get(DcMotor.class, "backLeft");

        // Set Motor Directions
        // Most robots require one side's motors to be reversed to drive forward properly.
        // Reversing the left side motors ensures positive power drives the robot forward.
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        // Set zero power behavior to BRAKE so the robot stops quickly when joystick input is zero
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Set motor run mode
        // For TeleOp without closed-loop speed regulation, RUN_WITHOUT_ENCODER is standard.
        // For Autonomous, this can be changed to RUN_USING_ENCODER or RUN_TO_POSITION.
        setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Stop all motors
        stop();
    }

    /**
     * Drive the Mecanum drivetrain using joystick inputs.
     *
     * @param axial   Forward/backward drive request (Positive = forward, Negative = backward)
     * @param lateral Left/right strafe request (Positive = strafe right, Negative = strafe left)
     * @param yaw     Left/right turn request (Positive = turn clockwise/right, Negative = turn counter-clockwise/left)
     */
    public void driveMecanum(double axial, double lateral, double yaw) {
        // Combine the joystick inputs to calculate power for each wheel
        double frontLeftPower  = axial + lateral + yaw;
        double frontRightPower = axial - lateral - yaw;
        double backLeftPower   = axial - lateral + yaw;
        double backRightPower  = axial + lateral - yaw;

        // Normalize motor powers so that no wheel power magnitude exceeds 1.0 (100%)
        double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower  /= max;
            frontRightPower /= max;
            backLeftPower   /= max;
            backRightPower  /= max;
        }

        // Send calculated powers to motors
        setDrivePowers(frontLeftPower, frontRightPower, backLeftPower, backRightPower);
    }

    /**
     * Set individual motor powers directly.
     *
     * @param fl Front Left power (-1.0 to 1.0)
     * @param fr Front Right power (-1.0 to 1.0)
     * @param bl Back Left power (-1.0 to 1.0)
     * @param br Back Right power (-1.0 to 1.0)
     */
    public void setDrivePowers(double fl, double fr, double bl, double br) {
        frontLeft.setPower(fl);
        frontRight.setPower(fr);
        backLeft.setPower(bl);
        backRight.setPower(br);
    }

    /**
     * Stop all motors.
     */
    public void stop() {
        setDrivePowers(0, 0, 0, 0);
    }

    /**
     * Set motor RunMode for all drivetrain motors.
     *
     * @param mode Desired RunMode (e.g. RUN_WITHOUT_ENCODER, RUN_USING_ENCODER, RUN_TO_POSITION)
     */
    public void setMode(DcMotor.RunMode mode) {
        frontLeft.setMode(mode);
        frontRight.setMode(mode);
        backLeft.setMode(mode);
        backRight.setMode(mode);
    }

    /**
     * Reset all motor encoders to 0. (Useful for Autonomous)
     */
    public void resetEncoders() {
        setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }
}
