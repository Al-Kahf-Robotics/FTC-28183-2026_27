package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Simple Mecanum Drive TeleOp OpMode using gamepads.
 * <p>
 * Uses gamepad1 joysticks:
 * - Left Stick Y : Forward / Backward
 * - Left Stick X : Strafe Left / Strafe Right
 * - Right Stick X: Turn Left / Turn Right
 */
@TeleOp(name = "Mecanum TeleOp", group = "Linear OpMode")
@SuppressWarnings("unused")
public class MecanumTeleOp extends LinearOpMode {

    /* Declare Hardware setup object */
    private final RobotHardware robot = new RobotHardware();

    @Override
    public void runOpMode() {
        // Initialize the robot hardware configuration
        robot.init(hardwareMap);

        telemetry.addData("Status", "Initialized");
        telemetry.addData(">", "Press Play to start TeleOp");
        telemetry.update();

        // Wait for the driver to press PLAY
        waitForStart();

        // Run until the driver presses STOP
        while (opModeIsActive()) {
            // Read joystick inputs
            // Note: gamepad left_stick_y is inverted in FTC (pushing stick forward yields negative value)
            double axial   = -gamepad1.left_stick_y;  // Drive Forward/Backward
            double lateral =  gamepad1.left_stick_x;  // Strafe Left/Right
            double yaw     =  gamepad1.right_stick_x;  // Turn Counter-Clockwise/Clockwise

            // Drive the robot using the Mecanum drive method in RobotHardware
            robot.driveMecanum(axial, lateral, yaw);

            // Display telemetry data on Driver Station
            telemetry.addData("Status", "Running");
            telemetry.addData("Joysticks", "Axial: %.2f | Lateral: %.2f | Yaw: %.2f", axial, lateral, yaw);
            telemetry.addData("Front Motors", "FL: %.2f | FR: %.2f", robot.frontLeft.getPower(), robot.frontRight.getPower());
            telemetry.addData("Back Motors",  "BL: %.2f | BR: %.2f", robot.backLeft.getPower(), robot.backRight.getPower());
            telemetry.update();
        }
    }
}
