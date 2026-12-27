package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Hardware setup class for the robot.
 * <p>
 * Configuration Tree Motor Names:
 * - frontRight : NeverRest 20 Gearmotor
 * - frontLeft  : NeverRest 20 Gearmotor
 * - backRight   : NeverRest 20 Gearmotor
 * - backLeft    : NeverRest 20 Gearmotor
 * <p>
 * Configuration Tree Odometry Computer:
 * - DeadWheelOdom : GoBilda Pinpoint Odometry Computer
 * <p>
 * This class can be initialized and reused by both TeleOp (now) and Autonomous (later) OpModes.
 */
@SuppressWarnings("unused")
public class RobotHardware {

    /* Declare Motor Objects */
    public DcMotor frontRight = null;
    public DcMotor frontLeft  = null;
    public DcMotor backRight  = null;
    public DcMotor backLeft   = null;

    /* Declare GoBilda Pinpoint Odometry Computer */
    public GoBildaPinpointDriver pinpoint = null;

    /* Constants for NeverRest 20 Motors */
    public static final double NEVERREST_20_TICKS_PER_REV = 537.6;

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
        // Define and Initialize Motors using the exact configuration tree names
        frontRight = ahwMap.get(DcMotor.class, "frontRight");
        frontLeft  = ahwMap.get(DcMotor.class, "frontLeft");
        backRight  = ahwMap.get(DcMotor.class, "backRight");
        backLeft   = ahwMap.get(DcMotor.class, "backLeft");

        // Set Motor Directions based on physical mounting orientation
        frontLeft.setDirection(DcMotor.Direction.FORWARD);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        // Set zero power behavior to BRAKE so the robot stops quickly when joystick input is zero
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Set motor run mode
        setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Stop all motors
        stop();

        // Initialize GoBilda Pinpoint Odometry Computer ("DeadWheelOdom")
        initPinpoint(ahwMap);
    }

    /**
     * Initialize and configure the GoBilda Pinpoint Odometry Computer.
     */
    private void initPinpoint(HardwareMap ahwMap) {
        try {
            pinpoint = ahwMap.get(GoBildaPinpointDriver.class, "DeadWheelOdom");

            /*
             * Set odometry pod offsets relative to the robot's center of rotation (in mm).
             * - X pod offset: sideways distance from center of rotation to X (forward) pod.
             *   Left of center = positive (+), Right of center = negative (-).
             * - Y pod offset: forward distance from center of rotation to Y (strafe) pod.
             *   Forward of center = positive (+), Backward of center = negative (-).
             * Configured: X pod 40 mm right (-40.0), Y pod 100 mm backward (-100.0).
             */
            pinpoint.setOffsets(-40.0, -100.0, DistanceUnit.MM);

            /*
             * Set odometry pod hardware type.
             * Default options:
             * - GoBildaOdometryPods.goBILDA_4_BAR_POD
             * - GoBildaOdometryPods.goBILDA_SWINGARM_POD
             * Custom resolution: pinpoint.setEncoderResolution(ticksPerUnit, DistanceUnit.MM);
             */
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

            /*
             * Set pod encoder directions.
             * - X (forward) pod must INCREASE when pushing robot FORWARD.
             * - Y (strafe) pod must INCREASE when pushing robot to the LEFT.
             */
            pinpoint.setEncoderDirections(
                    GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.REVERSED
            );

            // Reset position tracking to (0, 0, 0) and recalibrate IMU
            pinpoint.resetPosAndIMU();

            // Perform initial I2C read update so device status and version are populated immediately
            pinpoint.update();
        } catch (Exception e) {
            // Pinpoint device not found or configuration error
            pinpoint = null;
        }
    }

    /**
     * Update the odometry sensor readings. Call this once per loop iteration in OpModes.
     */
    public void updateOdometry() {
        if (pinpoint != null) {
            pinpoint.update();
        }
    }

    /**
     * Get current robot pose (position and heading).
     *
     * @return Pose2D containing X, Y, and Heading
     */
    public Pose2D getPose() {
        if (pinpoint != null) {
            return pinpoint.getPosition();
        }
        return new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0);
    }

    /**
     * Get current robot forward velocity (X velocity in inches/sec).
     */
    public double getVelX() {
        return pinpoint != null ? pinpoint.getVelX(DistanceUnit.INCH) : 0;
    }

    /**
     * Get current robot strafe velocity (Y velocity in inches/sec).
     */
    public double getVelY() {
        return pinpoint != null ? pinpoint.getVelY(DistanceUnit.INCH) : 0;
    }

    /**
     * Reset position tracking to (0, 0, 0).
     */
    public void resetOdometry() {
        if (pinpoint != null) {
            pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
        }
    }

    /**
     * Reset position tracking to a specific known pose.
     *
     * @param customPose Known starting pose
     */
    public void resetOdometry(Pose2D customPose) {
        if (pinpoint != null) {
            pinpoint.setPosition(customPose);
        }
    }

    /**
     * Drive the Mecanum drivetrain using joystick inputs.
     *
     * @param axial   Forward/backward drive request (Positive = forward, Negative = backward)
     * @param lateral Left/right strafe request (Positive = strafe right, Negative = strafe left)
     * @param yaw     Left/right turn request (Positive = turn clockwise/right, Negative = turn counter-clockwise/left)
     */
    public void driveMecanum(double axial, double lateral, double yaw) {
        double rawFl = axial + lateral + yaw;
        double rawFr = axial - lateral - yaw;
        double rawBl = axial - lateral + yaw;
        double rawBr = axial + lateral - yaw;

        double max = Math.max(1.0, Math.max(Math.abs(rawFl), Math.max(Math.abs(rawFr), Math.max(Math.abs(rawBl), Math.abs(rawBr)))));

        setDrivePowers(rawFl / max, rawFr / max, rawBl / max, rawBr / max);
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
