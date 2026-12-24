package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Mecanum Drive TeleOp OpMode with GoBilda Pinpoint Odometry integration.
 * <p>
 * Controls:
 * - Left Stick Y  : Drive Forward / Backward
 * - Left Stick X  : Strafe Left / Right
 * - Right Stick X : Turn Left / Right
 * - Gamepad 1 A   : Reset Odometry Position to (0, 0, 0)
 */
@TeleOp(name = "Mecanum TeleOp", group = "Linear OpMode")
@SuppressWarnings("unused")
public class MecanumTeleOp extends LinearOpMode {

    /* Declare Hardware setup object */
    private final RobotHardware robot = new RobotHardware();

    @Override
    public void runOpMode() {
        // Initialize robot hardware & Pinpoint odometry computer
        robot.init(hardwareMap);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Pinpoint Status", robot.pinpoint != null ? "Connected (DeadWheelOdom)" : "NOT FOUND!");
        telemetry.addData(">", "Press Play to start TeleOp");
        telemetry.update();

        // Wait for the driver to press PLAY
        waitForStart();

        // Run until driver presses STOP
        while (opModeIsActive()) {
            // Update Pinpoint Odometry computer readings
            robot.updateOdometry();

            // Check for position reset request
            if (gamepad1.a) {
                robot.resetOdometry();
            }

            // Read joystick inputs
            double axial   = -gamepad1.left_stick_y;  // Drive Forward/Backward
            double lateral =  gamepad1.left_stick_x;  // Strafe Left/Right
            double yaw     =  gamepad1.right_stick_x;  // Turn Left/Right

            // Drive the robot
            robot.driveMecanum(axial, lateral, yaw);

            // Fetch current estimated pose and velocity from Pinpoint
            Pose2D pose = robot.getPose();

            // Display Telemetry on Driver Station
            telemetry.addData("Status", "Running");
            telemetry.addData("--- ODOMETRY (Pinpoint) ---", "");
            telemetry.addData("X Position (in)", "%.2f", pose.getX(DistanceUnit.INCH));
            telemetry.addData("Y Position (in)", "%.2f", pose.getY(DistanceUnit.INCH));
            telemetry.addData("Heading (deg)", "%.2f°", pose.getHeading(AngleUnit.DEGREES));
            telemetry.addData("X Vel (in/s)", "%.2f", robot.getVelX());
            telemetry.addData("Y Vel (in/s)", "%.2f", robot.getVelY());
            if (robot.pinpoint != null) {
                telemetry.addData("Pinpoint Status", robot.pinpoint.getDeviceStatus());
            }

            telemetry.addData("--- DRIVETRAIN ---", "");
            telemetry.addData("Joysticks", "Axial: %.2f | Lateral: %.2f | Yaw: %.2f", axial, lateral, yaw);
            telemetry.addData("Front Motors", "FL: %.2f | FR: %.2f", robot.frontLeft.getPower(), robot.frontRight.getPower());
            telemetry.addData("Back Motors",  "BL: %.2f | BR: %.2f", robot.backLeft.getPower(), robot.backRight.getPower());
            telemetry.update();
        }
    }
}
