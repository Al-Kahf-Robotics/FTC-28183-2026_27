package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Dedicated Test & Calibration OpMode for GoBilda Pinpoint Odometry Computer ("DeadWheelOdom").
 * All linear measurements and pod offsets are displayed in millimeters (mm).
 * Button prompts on the Driver Station automatically adapt to PlayStation vs Logitech/Xbox controllers.
 * <p>
 * Movement & Rotation Tests (Gamepad 1 - PlayStation / Logitech):
 * - Triangle (△) / Y  : Drive Forward 1000 mm (1.0 m)
 * - Cross    (✕) / A  : Drive Backward 1000 mm (1.0 m)
 * - Square   (□) / X  : Strafe Left 1000 mm (1.0 m)
 * - Circle   (○) / B  : Strafe Right 1000 mm (1.0 m)
 * - R1 / RB           : Rotate 360° Clockwise
 * - R2 / RT           : Rotate 360° Counter-Clockwise
 * <p>
 * Pod Offset Editing, Calibration & Verification:
 * - D-Pad Left  (◀) : Edit X & Y Offsets manually on Driver Station (▲/▼ adjust, ▶ switch X/Y, ✕/A step 10/1/0.1 mm)
 * - D-Pad Up    (▲) : Auto-Calibrate X & Y Pod Offsets (mm) via 720° motor spin + circle fit
 * - D-Pad Right (▶) : Manual Hand-Pivot Offset Calibration (motors FLOAT; rotate by hand & press ▶ to apply)
 * - D-Pad Down  (▼) : Verify Pod Offsets via 360° Spin-Drift Audit (checks 180° peak vs 360° end drift)
 * <p>
 * Safety & Utility Controls:
 * - L1 / LB or Any Joystick : Immediately cancel active test (restores offsets & BRAKE if calibration cancelled)
 * - L2 / LT                 : Stop & Reset Position (0, 0, 0°) and Recalibrate IMU
 */
@TeleOp(name = "Pinpoint Test & Calibration", group = "Test")
@SuppressWarnings("unused")
public class PinpointTestOpMode extends LinearOpMode {

    private enum AutoTest {
        NONE(0.0, 0.0, 0.0, false),
        FORWARD_1M(1000.0, 0.0, 0.0, false),
        BACKWARD_1M(-1000.0, 0.0, 0.0, false),
        STRAFE_LEFT_1M(0.0, 1000.0, 0.0, false),
        STRAFE_RIGHT_1M(0.0, -1000.0, 0.0, false),
        ROTATE_CW_360(0.0, 0.0, -360.0, true),
        ROTATE_CCW_360(0.0, 0.0, 360.0, true),
        VERIFY_OFFSETS(0.0, 0.0, 360.0, true),
        AUTO_CALIBRATE_OFFSETS(0.0, 0.0, 720.0, true),
        MANUAL_CALIBRATE_OFFSETS(0.0, 0.0, 360.0, true),
        EDIT_OFFSETS(0.0, 0.0, 0.0, false);

        final double deltaForwardMm;
        final double deltaLeftMm;
        final double deltaHeadingDeg;
        final boolean rotationOnly;

        AutoTest(double deltaForwardMm, double deltaLeftMm, double deltaHeadingDeg, boolean rotationOnly) {
            this.deltaForwardMm = deltaForwardMm;
            this.deltaLeftMm = deltaLeftMm;
            this.deltaHeadingDeg = deltaHeadingDeg;
            this.rotationOnly = rotationOnly;
        }
    }

    private enum CalibStage {
        ZEROING,
        SPINNING,
        BRAKING
    }

    private static final class CircleFitResult {
        final double centerXMm;
        final double centerYMm;
        final double radiusMm;
        final double rmsResidualMm;

        CircleFitResult(double centerXMm, double centerYMm, double radiusMm, double rmsResidualMm) {
            this.centerXMm = centerXMm;
            this.centerYMm = centerYMm;
            this.radiusMm = radiusMm;
            this.rmsResidualMm = rmsResidualMm;
        }
    }

    /* Closed-loop motion control constants (units in mm and degrees) */
    private static final double KP_DRIVE_PER_MM = 0.0016;
    private static final double KP_STRAFE_PER_MM = 0.0018;
    private static final double KP_TURN = 0.010;
    private static final double KD_TURN = 0.0012;
    private static final double KP_HEADING_HOLD = 0.020;

    private static final double MAX_DRIVE_POWER = 0.45;
    private static final double MAX_STRAFE_POWER = 0.50;
    private static final double MAX_TURN_POWER = 0.45;
    private static final double MAX_HEADING_HOLD_POWER = 0.25;
    private static final double CALIB_SPIN_POWER = 0.40;

    private static final double MIN_DRIVE_POWER = 0.12;
    private static final double MIN_STRAFE_POWER = 0.16;
    private static final double MIN_TURN_POWER = 0.12;

    private static final double LINEAR_TOLERANCE_MM = 15.0;       // 15 mm
    private static final double HEADING_TOLERANCE_DEG = 2.0;      // 2.0 deg
    private static final double ROTATION_TOLERANCE_DEG = 2.0;     // 2.0 deg

    private static final double SETTLE_LINEAR_SPEED_MMPS = 80.0;  // 80 mm/s
    private static final double SETTLE_ANGULAR_SPEED_DPS = 10.0;  // 10 deg/s
    private static final double SETTLE_TIME_SEC = 0.15;           // 150 ms
    private static final double SOFT_START_RAMP_SEC = 0.25;       // 250 ms
    private static final double MOVE_TIMEOUT_SEC = 6.5;           // 6.5 s max for 1m / 360° tests
    private static final double CALIB_TIMEOUT_SEC = 10.0;         // 10.0 s max for 720° calibration
    private static final double CALIB_ZERO_WAIT_SEC = 0.20;       // 200 ms I2C settle wait
    private static final double CALIB_BRAKE_WAIT_SEC = 0.20;      // 200 ms stop wait before solving
    private static final double CALIB_TARGET_TURN_DEG = 720.0;    // 2 full rotations (auto-spin)
    private static final double MANUAL_MIN_TURN_DEG = 180.0;      // Minimum turn required for hand-pivot
    private static final double MANUAL_RECOMMENDED_TURN_DEG = 360.0;
    private static final double CALIB_SAMPLE_STEP_DEG = 2.0;      // Sample every 2° for uniform circle weighting
    private static final double STICK_CANCEL_THRESHOLD = 0.15;

    /* Offset verification quality thresholds (in mm of peak drift during 360° spin) */
    private static final double VERIFY_PASS_MAX_DRIFT_MM = 25.0;
    private static final double VERIFY_WARN_MAX_DRIFT_MM = 45.0;

    /* HTML color palette for dark Driver Station theme */
    private static final String COLOR_HEADER = "#4FC3F7";
    private static final String COLOR_GOOD   = "#69F0AE";
    private static final String COLOR_WARN   = "#FFD54F";
    private static final String COLOR_BAD    = "#FF5252";
    private static final String COLOR_MUTED  = "#B0BEC5";

    private final RobotHardware robot = new RobotHardware();
    private final ElapsedTime testTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();
    private final List<double[]> calibSamplesMm = new ArrayList<>();

    private AutoTest activeTest = AutoTest.NONE;
    private CalibStage calibStage = CalibStage.ZEROING;
    private boolean isSettling = false;

    /* Active & calibrated offset tracking (cached so we don't poll extra I2C registers every loop) */
    private double activeXOffsetMm = -40.0;
    private double activeYOffsetMm = -100.0;
    private double backupXOffsetMm = -40.0;
    private double backupYOffsetMm = -100.0;
    private String calibratedCodeHint = "";

    /* Persistent result summary lines for the Driver Station card */
    private String lastResultTitleHtml = "<font color='#B0BEC5'>No test run yet</font>";
    private String lastResultDetailHtml = "";

    /* Starting & target pose for active maneuver */
    private double startXMm = 0.0;
    private double startYMm = 0.0;
    private double startHeadingDeg = 0.0;

    private double targetXMm = 0.0;
    private double targetYMm = 0.0;
    private double targetHeadingDeg = 0.0;

    /* Live progress & diagnostics for active maneuver */
    private double activeProgress01 = 0.0;
    private double remForwardMm = 0.0;
    private double remLeftMm = 0.0;
    private double remHeadingDeg = 0.0;

    /* Verify-offsets live tracking */
    private double verifyLiveDriftMm = 0.0;
    private double verifyPeakDriftMm = 0.0;
    private double verifyDrift180Mm = 0.0;
    private double verifyClosest180DiffDeg = 999.0;

    /* Auto & manual hand-pivot calibration live tracking */
    private double calibTurnedDeg = 0.0;
    private double calibLastSampleHeadingDeg = 0.0;
    private boolean calibHasFirstSample = false;
    private String manualLivePreviewHtml = "";
    private String manualHintHtml = "";

    /* Manual Driver Station offset editor state (D-Pad Left ◀) */
    private static final double[] EDIT_STEP_SIZES_MM = {10.0, 1.0, 0.1};
    private int editStepIndex = 0;
    private boolean editingYAxis = false;
    private double editXOffsetMm = -40.0;
    private double editYOffsetMm = -100.0;

    @Override
    public void runOpMode() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        telemetry.setMsTransmissionInterval(80);

        robot.init(hardwareMap);

        if (robot.pinpoint != null) {
            activeXOffsetMm = robot.pinpoint.getXOffset(DistanceUnit.MM);
            activeYOffsetMm = robot.pinpoint.getYOffset(DistanceUnit.MM);
        }

        while (opModeInInit()) {
            if (robot.pinpoint != null) {
                robot.updateOdometry();
            }
            renderInitTelemetry();
            sleep(50);
        }

        // Clear any button presses from INIT (e.g. Options/Start + Cross/A gamepad assignment)
        gamepad1.resetEdgeDetection();

        while (opModeIsActive()) {
            robot.updateOdometry();

            // Read all button edge events once per loop so no button stays stale-latched
            boolean trianglePressed = gamepad1.triangleWasPressed();
            boolean crossPressed    = gamepad1.crossWasPressed();
            boolean squarePressed   = gamepad1.squareWasPressed();
            boolean circlePressed   = gamepad1.circleWasPressed();
            boolean r1Pressed       = gamepad1.rightBumperWasPressed();
            boolean r2Pressed       = gamepad1.rightTriggerWasPressed();
            boolean dpadUpPressed    = gamepad1.dpadUpWasPressed();
            boolean dpadRightPressed = gamepad1.dpadRightWasPressed();
            boolean dpadDownPressed  = gamepad1.dpadDownWasPressed();
            boolean dpadLeftPressed  = gamepad1.dpadLeftWasPressed();
            boolean l1Pressed        = gamepad1.leftBumperWasPressed();
            boolean l2Pressed        = gamepad1.leftTriggerWasPressed();

            double stickAxial   = -gamepad1.left_stick_y;
            double stickLateral =  gamepad1.left_stick_x;
            double stickYaw     =  gamepad1.right_stick_x;
            boolean stickMoved  = Math.abs(stickAxial) > STICK_CANCEL_THRESHOLD
                    || Math.abs(stickLateral) > STICK_CANCEL_THRESHOLD
                    || Math.abs(stickYaw) > STICK_CANCEL_THRESHOLD;

            // L2 / LT: Stop any active test and reset Position & IMU
            if (l2Pressed) {
                if (activeTest != AutoTest.NONE) {
                    cancelActiveTest("CANCELLED (IMU Reset)");
                } else {
                    robot.stop();
                }
                if (robot.pinpoint != null) {
                    robot.pinpoint.resetPosAndIMU();
                    lastResultTitleHtml = colorBold(COLOR_HEADER, "Reset Pos &amp; IMU to (0, 0, 0°)");
                    lastResultDetailHtml = "Keep robot stationary until status is READY.";
                }
            } else if (activeTest == AutoTest.EDIT_OFFSETS) {
                if (l1Pressed) {
                    cancelActiveTest("CANCELLED");
                } else {
                    runOffsetEditorStep(dpadLeftPressed, dpadRightPressed, dpadUpPressed, dpadDownPressed, crossPressed);
                }
            } else if (activeTest != AutoTest.NONE) {
                // Cancel active test on L1 / LB or manual joystick input
                if (l1Pressed || stickMoved) {
                    cancelActiveTest("CANCELLED");
                } else if (activeTest == AutoTest.AUTO_CALIBRATE_OFFSETS) {
                    runAutoCalibrationStep();
                } else if (activeTest == AutoTest.MANUAL_CALIBRATE_OFFSETS) {
                    runManualCalibrationStep(dpadRightPressed);
                } else {
                    runMotionTestStep();
                }
            } else {
                // Idle: trigger automated test, open offset editor, or allow manual joystick driving
                if (dpadLeftPressed) {
                    startOffsetEditor();
                } else if (dpadUpPressed) {
                    startAutoCalibration();
                } else if (dpadRightPressed) {
                    startManualCalibration();
                } else if (dpadDownPressed) {
                    startMotionTest(AutoTest.VERIFY_OFFSETS);
                } else if (trianglePressed) {
                    startMotionTest(AutoTest.FORWARD_1M);
                } else if (crossPressed) {
                    startMotionTest(AutoTest.BACKWARD_1M);
                } else if (squarePressed) {
                    startMotionTest(AutoTest.STRAFE_LEFT_1M);
                } else if (circlePressed) {
                    startMotionTest(AutoTest.STRAFE_RIGHT_1M);
                } else if (r1Pressed) {
                    startMotionTest(AutoTest.ROTATE_CW_360);
                } else if (r2Pressed) {
                    startMotionTest(AutoTest.ROTATE_CCW_360);
                } else {
                    robot.driveMecanum(stickAxial, stickLateral, stickYaw);
                }
            }

            renderRunningTelemetry();
        }

        setDriveZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.stop();
    }

    /**
     * Checks whether Pinpoint is missing or not in READY state before starting an automated maneuver.
     */
    private boolean isPinpointNotReady() {
        if (robot.pinpoint == null) {
            robot.stop();
            lastResultTitleHtml = colorBold(COLOR_BAD, "Blocked: Pinpoint NOT FOUND");
            lastResultDetailHtml = "Check 'DeadWheelOdom' in Hardware Map.";
            return true;
        }
        GoBildaPinpointDriver.DeviceStatus status = robot.pinpoint.getDeviceStatus();
        if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
            robot.stop();
            lastResultTitleHtml = colorBold(COLOR_WARN, "Blocked: Pinpoint is " + status);
            lastResultDetailHtml = "Wait for READY or check pod cables.";
            return true;
        }
        return false;
    }

    /**
     * Starts a 1000 mm linear test, 360° rotation test, or 360° offset-verification spin.
     */
    private void startMotionTest(AutoTest test) {
        if (isPinpointNotReady()) {
            return;
        }

        startXMm = robot.pinpoint.getPosX(DistanceUnit.MM);
        startYMm = robot.pinpoint.getPosY(DistanceUnit.MM);
        startHeadingDeg = robot.pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);
        double startRad = Math.toRadians(startHeadingDeg);

        targetXMm = startXMm + (test.deltaForwardMm * Math.cos(startRad)) - (test.deltaLeftMm * Math.sin(startRad));
        targetYMm = startYMm + (test.deltaForwardMm * Math.sin(startRad)) + (test.deltaLeftMm * Math.cos(startRad));
        targetHeadingDeg = startHeadingDeg + test.deltaHeadingDeg;

        verifyLiveDriftMm = 0.0;
        verifyPeakDriftMm = 0.0;
        verifyDrift180Mm = 0.0;
        verifyClosest180DiffDeg = 999.0;

        activeProgress01 = 0.0;
        activeTest = test;
        isSettling = false;
        testTimer.reset();
        settleTimer.reset();
    }

    /**
     * Opens the on-screen Driver Station offset editor (D-Pad Left ◀).
     */
    private void startOffsetEditor() {
        robot.stop();
        editXOffsetMm = Math.round(activeXOffsetMm * 10.0) / 10.0;
        editYOffsetMm = Math.round(activeYOffsetMm * 10.0) / 10.0;
        editingYAxis = false;
        activeTest = AutoTest.EDIT_OFFSETS;
    }

    /**
     * Processes D-Pad and step-size button taps inside the Driver Station offset editor.
     */
    private void runOffsetEditorStep(
            boolean savePressed,
            boolean switchAxisPressed,
            boolean upPressed,
            boolean downPressed,
            boolean stepCyclePressed) {
        robot.stop();

        if (savePressed) {
            activeXOffsetMm = editXOffsetMm;
            activeYOffsetMm = editYOffsetMm;
            if (robot.pinpoint != null) {
                robot.pinpoint.setOffsets(activeXOffsetMm, activeYOffsetMm, DistanceUnit.MM);
            }
            calibratedCodeHint = String.format(
                    Locale.US,
                    "pinpoint.setOffsets(%.1f, %.1f, DistanceUnit.MM);",
                    activeXOffsetMm, activeYOffsetMm
            );
            lastResultTitleHtml = colorBold(COLOR_GOOD, String.format(
                    Locale.US,
                    "Edited Offsets! X = %+.1f mm | Y = %+.1f mm",
                    activeXOffsetMm, activeYOffsetMm
            ));
            lastResultDetailHtml = "Applied live to Pinpoint • Press ▼ to verify!";
            activeTest = AutoTest.NONE;
            return;
        }

        if (switchAxisPressed) {
            editingYAxis = !editingYAxis;
        }

        if (stepCyclePressed) {
            editStepIndex = (editStepIndex + 1) % EDIT_STEP_SIZES_MM.length;
        }

        double stepMm = EDIT_STEP_SIZES_MM[editStepIndex];
        double deltaMm = (upPressed ? stepMm : 0.0) - (downPressed ? stepMm : 0.0);
        if (deltaMm != 0.0) {
            if (editingYAxis) {
                editYOffsetMm = Math.round((editYOffsetMm + deltaMm) * 10.0) / 10.0;
            } else {
                editXOffsetMm = Math.round((editXOffsetMm + deltaMm) * 10.0) / 10.0;
            }
        }
    }

    /**
     * Starts the 720° in-place motor spin procedure to compute X and Y pod offsets in mm.
     */
    private void startAutoCalibration() {
        beginCalibrationSession(AutoTest.AUTO_CALIBRATE_OFFSETS, DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * Starts manual hand-pivot offset calibration (sets motors to FLOAT for easy hand turning).
     */
    private void startManualCalibration() {
        beginCalibrationSession(AutoTest.MANUAL_CALIBRATE_OFFSETS, DcMotor.ZeroPowerBehavior.FLOAT);
    }

    private void beginCalibrationSession(AutoTest mode, DcMotor.ZeroPowerBehavior zeroPowerBehavior) {
        if (isPinpointNotReady()) {
            return;
        }

        robot.stop();
        setDriveZeroPowerBehavior(zeroPowerBehavior);

        backupXOffsetMm = activeXOffsetMm;
        backupYOffsetMm = activeYOffsetMm;

        // Zero offsets and position so Pinpoint tracks the raw intersection of the two pods
        robot.pinpoint.setOffsets(0.0, 0.0, DistanceUnit.MM);
        robot.pinpoint.setPosition(new Pose2D(DistanceUnit.MM, 0.0, 0.0, AngleUnit.RADIANS, 0.0));

        calibSamplesMm.clear();
        calibTurnedDeg = 0.0;
        calibLastSampleHeadingDeg = 0.0;
        calibHasFirstSample = false;
        manualLivePreviewHtml = "";
        manualHintHtml = "";
        activeProgress01 = 0.0;
        calibStage = CalibStage.ZEROING;
        activeTest = mode;
        testTimer.reset();
        settleTimer.reset();
    }

    private void setDriveZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        robot.frontLeft.setZeroPowerBehavior(behavior);
        robot.frontRight.setZeroPowerBehavior(behavior);
        robot.backLeft.setZeroPowerBehavior(behavior);
        robot.backRight.setZeroPowerBehavior(behavior);
    }

    /**
     * Records a pose sample in the initial heading frame whenever heading changes by >= 2°,
     * ensuring uniform angular weighting even if speed changes or hands pause.
     */
    private void recordCalibrationSampleIfStepped(double curXMm, double curYMm, double curHeadingDeg) {
        if (!calibHasFirstSample || Math.abs(curHeadingDeg - calibLastSampleHeadingDeg) >= CALIB_SAMPLE_STEP_DEG) {
            double dx = curXMm - startXMm;
            double dy = curYMm - startYMm;
            double startRad = Math.toRadians(startHeadingDeg);
            double relXMm = (dx * Math.cos(startRad)) + (dy * Math.sin(startRad));
            double relYMm = (-dx * Math.sin(startRad)) + (dy * Math.cos(startRad));
            calibSamplesMm.add(new double[]{relXMm, relYMm});
            calibLastSampleHeadingDeg = curHeadingDeg;
            calibHasFirstSample = true;
        }
    }

    /**
     * Executes one non-blocking step of the 720° Auto-Offset Calibration state machine.
     */
    private void runAutoCalibrationStep() {
        if (robot.pinpoint == null || robot.pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            cancelActiveTest("ABORTED (Pinpoint Fault)");
            return;
        }
        if (testTimer.seconds() > CALIB_TIMEOUT_SEC) {
            cancelActiveTest("TIMEOUT (Turned " + Math.round(calibTurnedDeg) + "°)");
            return;
        }

        switch (calibStage) {
            case ZEROING:
                robot.stop();
                // Allow ~200 ms for the zeroed offsets & pose to take effect across I2C
                if (settleTimer.seconds() >= CALIB_ZERO_WAIT_SEC) {
                    startXMm = robot.pinpoint.getPosX(DistanceUnit.MM);
                    startYMm = robot.pinpoint.getPosY(DistanceUnit.MM);
                    startHeadingDeg = robot.pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);
                    calibStage = CalibStage.SPINNING;
                    settleTimer.reset();
                }
                break;

            case SPINNING:
                double curXMm = robot.pinpoint.getPosX(DistanceUnit.MM);
                double curYMm = robot.pinpoint.getPosY(DistanceUnit.MM);
                double curHeadingDeg = robot.pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);

                recordCalibrationSampleIfStepped(curXMm, curYMm, curHeadingDeg);

                calibTurnedDeg = Math.abs(curHeadingDeg - startHeadingDeg);
                activeProgress01 = Range.clip(calibTurnedDeg / CALIB_TARGET_TURN_DEG, 0.0, 1.0);

                if (calibTurnedDeg >= CALIB_TARGET_TURN_DEG) {
                    robot.stop();
                    calibStage = CalibStage.BRAKING;
                    settleTimer.reset();
                } else {
                    // Smooth ramp-up CCW spin in place (driveMecanum negative yaw = CCW)
                    double ramp = Range.clip(0.30 + 0.70 * (settleTimer.seconds() / SOFT_START_RAMP_SEC), 0.30, 1.0);
                    robot.driveMecanum(0.0, 0.0, -CALIB_SPIN_POWER * ramp);
                }
                break;

            case BRAKING:
                robot.stop();
                if (settleTimer.seconds() >= CALIB_BRAKE_WAIT_SEC) {
                    completeCalibration("Auto-Offsets");
                }
                break;
        }
    }

    /**
     * Executes one step of Manual Hand-Pivot Calibration: motors stay off in FLOAT mode while the
     * user rotates the robot by hand on a marked tile square, then presses D-Pad Right (▶) to apply.
     */
    private void runManualCalibrationStep(boolean finishPressed) {
        if (robot.pinpoint == null || robot.pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            cancelActiveTest("ABORTED (Pinpoint Fault)");
            return;
        }

        robot.stop();

        if (calibStage == CalibStage.ZEROING) {
            if (settleTimer.seconds() >= CALIB_ZERO_WAIT_SEC) {
                startXMm = robot.pinpoint.getPosX(DistanceUnit.MM);
                startYMm = robot.pinpoint.getPosY(DistanceUnit.MM);
                startHeadingDeg = robot.pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);
                calibStage = CalibStage.SPINNING;
                settleTimer.reset();
            }
            return;
        }

        double curXMm = robot.pinpoint.getPosX(DistanceUnit.MM);
        double curYMm = robot.pinpoint.getPosY(DistanceUnit.MM);
        double curHeadingDeg = robot.pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);

        recordCalibrationSampleIfStepped(curXMm, curYMm, curHeadingDeg);

        calibTurnedDeg = Math.abs(curHeadingDeg - startHeadingDeg);
        activeProgress01 = Range.clip(calibTurnedDeg / MANUAL_RECOMMENDED_TURN_DEG, 0.0, 1.0);

        // Show live fitted offset preview once user has rotated at least 180°
        if (calibTurnedDeg >= MANUAL_MIN_TURN_DEG && calibSamplesMm.size() >= 30) {
            manualHintHtml = "";
            CircleFitResult preview = fitCircleMm(calibSamplesMm);
            if (preview != null && !Double.isNaN(preview.radiusMm) && preview.radiusMm <= 450.0) {
                String rmsColor = (preview.rmsResidualMm <= 10.0) ? COLOR_GOOD : COLOR_WARN;
                manualLivePreviewHtml = mono(String.format(
                        Locale.US, "X %+.1f | Y %+.1f mm ", -preview.centerYMm, -preview.centerXMm))
                        + colorBold(rmsColor, String.format(Locale.US, "(RMS %.1f mm)", preview.rmsResidualMm));
            }
        } else {
            manualLivePreviewHtml = muted("Turn at least 180° by hand for live fit...");
        }

        if (finishPressed) {
            if (calibTurnedDeg < MANUAL_MIN_TURN_DEG || calibSamplesMm.size() < 30) {
                manualHintHtml = colorBold(COLOR_WARN, String.format(
                        Locale.US, "Turn %.0f° more before pressing ▶ to apply",
                        Math.max(0.0, MANUAL_MIN_TURN_DEG - calibTurnedDeg)));
            } else {
                completeCalibration("Hand-Pivot");
            }
        }
    }

    /**
     * Solves the least-squares circle fit on the recorded calibration samples and applies offsets live.
     */
    private void completeCalibration(String modeName) {
        robot.stop();
        setDriveZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        if (calibSamplesMm.size() < 30) {
            restoreBackupOffsets();
            lastResultTitleHtml = colorBold(COLOR_BAD, modeName + " FAILED (Too few samples)");
            lastResultDetailHtml = "Recorded only " + calibSamplesMm.size() + " samples; restored previous offsets.";
            activeTest = AutoTest.NONE;
            return;
        }

        CircleFitResult fit = fitCircleMm(calibSamplesMm);
        if (fit == null || Double.isNaN(fit.radiusMm) || fit.radiusMm > 450.0 || fit.rmsResidualMm > 25.0) {
            restoreBackupOffsets();
            String reason = (fit == null) ? "Collinear motion"
                    : String.format(Locale.US, "Radius %.0f mm, Fit RMS %.1f mm", fit.radiusMm, fit.rmsResidualMm);
            lastResultTitleHtml = colorBold(COLOR_BAD, modeName + " REJECTED (Robot shifted)");
            lastResultDetailHtml = reason + " — keep pivot centered &amp; retry.";
            activeTest = AutoTest.NONE;
            return;
        }

        // Circle center (cx, cy) in initial robot frame gives true offsets: xOffset = -cy, yOffset = -cx
        activeXOffsetMm = -fit.centerYMm;
        activeYOffsetMm = -fit.centerXMm;

        robot.pinpoint.setOffsets(activeXOffsetMm, activeYOffsetMm, DistanceUnit.MM);
        robot.pinpoint.setPosition(new Pose2D(DistanceUnit.MM, 0.0, 0.0, AngleUnit.RADIANS, 0.0));

        calibratedCodeHint = String.format(
                Locale.US,
                "pinpoint.setOffsets(%.1f, %.1f, DistanceUnit.MM);",
                activeXOffsetMm, activeYOffsetMm
        );

        String fitColor = (fit.rmsResidualMm <= 12.0) ? COLOR_GOOD : COLOR_WARN;
        lastResultTitleHtml = colorBold(fitColor, String.format(
                Locale.US,
                "%s! X = %+.1f mm | Y = %+.1f mm",
                modeName, activeXOffsetMm, activeYOffsetMm
        ));
        lastResultDetailHtml = String.format(
                Locale.US,
                "Turned %.0f° | Fit RMS: %.1f mm (%d pts) • Press ▼ to verify!",
                calibTurnedDeg, fit.rmsResidualMm, calibSamplesMm.size()
        );

        activeTest = AutoTest.NONE;
    }

    /**
     * Least-squares Kasa circle fit returning (centerX, centerY, radius, rmsResidual) in mm.
     */
    private static CircleFitResult fitCircleMm(List<double[]> points) {
        int n = points.size();
        double sumX = 0.0;
        double sumY = 0.0;
        for (double[] p : points) {
            sumX += p[0];
            sumY += p[1];
        }
        double meanX = sumX / n;
        double meanY = sumY / n;

        double suu = 0.0;
        double suv = 0.0;
        double svv = 0.0;
        double su = 0.0;
        double sv = 0.0;
        double maxDistFromMean = 0.0;

        for (double[] p : points) {
            double u = p[0] - meanX;
            double v = p[1] - meanY;
            double r2 = (u * u) + (v * v);
            maxDistFromMean = Math.max(maxDistFromMean, Math.sqrt(r2));
            suu += u * u;
            suv += u * v;
            svv += v * v;
            su += u * r2;
            sv += v * r2;
        }

        // Handle dead-center pods (< 3 mm spread across 2 full rotations)
        if (maxDistFromMean < 3.0) {
            return new CircleFitResult(0.0, 0.0, 0.0, maxDistFromMean);
        }

        double det = 2.0 * ((suu * svv) - (suv * suv));
        if (Math.abs(det) < 1e-6) {
            return null;
        }

        double uc = ((su * svv) - (sv * suv)) / det;
        double vc = ((sv * suu) - (su * suv)) / det;
        double centerX = meanX + uc;
        double centerY = meanY + vc;
        double radius = Math.sqrt((uc * uc) + (vc * vc) + ((suu + svv) / n));

        double sqResidualSum = 0.0;
        for (double[] p : points) {
            double residual = Math.hypot(p[0] - centerX, p[1] - centerY) - radius;
            sqResidualSum += residual * residual;
        }
        return new CircleFitResult(centerX, centerY, radius, Math.sqrt(sqResidualSum / n));
    }

    /**
     * Executes one control-loop iteration for linear (1000 mm), rotation (360°), or offset-verify tests.
     */
    private void runMotionTestStep() {
        if (robot.pinpoint == null || robot.pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            finishMotionTest("ABORTED (Pinpoint Fault)");
            return;
        }
        if (testTimer.seconds() > MOVE_TIMEOUT_SEC) {
            finishMotionTest("TIMEOUT");
            return;
        }

        double curXMm = robot.pinpoint.getPosX(DistanceUnit.MM);
        double curYMm = robot.pinpoint.getPosY(DistanceUnit.MM);
        double curHeadingDeg = robot.pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);
        double curRad = Math.toRadians(curHeadingDeg);

        double linearSpeedMmps = Math.hypot(
                robot.pinpoint.getVelX(DistanceUnit.MM),
                robot.pinpoint.getVelY(DistanceUnit.MM)
        );
        double headingVelDps = robot.pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);

        // Project field position error onto the robot's current body axes (+forward, +left)
        double dxFieldMm = targetXMm - curXMm;
        double dyFieldMm = targetYMm - curYMm;
        double errForwardMm = (dxFieldMm * Math.cos(curRad)) + (dyFieldMm * Math.sin(curRad));
        double errLeftMm    = (-dxFieldMm * Math.sin(curRad)) + (dyFieldMm * Math.cos(curRad));
        double errHeadingDeg = targetHeadingDeg - curHeadingDeg; // + = CCW needed, - = CW needed

        remForwardMm = errForwardMm;
        remLeftMm = errLeftMm;
        remHeadingDeg = errHeadingDeg;

        // Track drift metrics during D-Pad Down offset verification spin
        if (activeTest == AutoTest.VERIFY_OFFSETS) {
            verifyLiveDriftMm = Math.hypot(curXMm - startXMm, curYMm - startYMm);
            verifyPeakDriftMm = Math.max(verifyPeakDriftMm, verifyLiveDriftMm);
            double turnedDeg = Math.abs(curHeadingDeg - startHeadingDeg);
            double diffFrom180 = Math.abs(turnedDeg - 180.0);
            if (diffFrom180 < verifyClosest180DiffDeg) {
                verifyClosest180DiffDeg = diffFrom180;
                verifyDrift180Mm = verifyLiveDriftMm;
            }
        }

        // Update progress bar percentage
        if (activeTest.rotationOnly) {
            double totalTurn = Math.abs(activeTest.deltaHeadingDeg);
            activeProgress01 = Range.clip(1.0 - (Math.abs(errHeadingDeg) / totalTurn), 0.0, 1.0);
        } else {
            double totalDistMm = Math.hypot(activeTest.deltaForwardMm, activeTest.deltaLeftMm);
            double remDistMm = Math.hypot(errForwardMm, errLeftMm);
            activeProgress01 = Range.clip(1.0 - (remDistMm / totalDistMm), 0.0, 1.0);
        }

        boolean atTarget;
        if (activeTest.rotationOnly) {
            atTarget = Math.abs(errHeadingDeg) <= ROTATION_TOLERANCE_DEG
                    && Math.abs(headingVelDps) <= SETTLE_ANGULAR_SPEED_DPS;
        } else {
            atTarget = Math.abs(errForwardMm) <= LINEAR_TOLERANCE_MM
                    && Math.abs(errLeftMm) <= LINEAR_TOLERANCE_MM
                    && Math.abs(errHeadingDeg) <= HEADING_TOLERANCE_DEG
                    && linearSpeedMmps <= SETTLE_LINEAR_SPEED_MMPS;
        }

        if (atTarget) {
            robot.stop();
            if (!isSettling) {
                isSettling = true;
                settleTimer.reset();
            } else if (settleTimer.seconds() >= SETTLE_TIME_SEC) {
                finishMotionTest("DONE");
            }
            return;
        }
        isSettling = false;

        // Smooth ramp-up over the first 250 ms to avoid wheel slip on start
        double rampScale = Range.clip(0.25 + 0.75 * (testTimer.seconds() / SOFT_START_RAMP_SEC), 0.25, 1.0);

        if (activeTest.rotationOnly) {
            double yaw = computeRotationYaw(errHeadingDeg, headingVelDps, MAX_TURN_POWER * rampScale);
            robot.driveMecanum(0.0, 0.0, yaw);
        } else {
            double axial = computeLinearCommand(
                    errForwardMm, KP_DRIVE_PER_MM, MAX_DRIVE_POWER * rampScale, MIN_DRIVE_POWER, linearSpeedMmps);
            // driveMecanum lateral: + = right, - = left (opposite sign of +left errLeftMm)
            double lateral = computeLinearCommand(
                    -errLeftMm, KP_STRAFE_PER_MM, MAX_STRAFE_POWER * rampScale, MIN_STRAFE_POWER, linearSpeedMmps);
            double yaw = computeHeadingHoldYaw(errHeadingDeg, headingVelDps);
            robot.driveMecanum(axial, lateral, yaw);
        }
    }

    private double computeLinearCommand(
            double signedErrorMm, double kpPerMm, double maxPower, double minPower, double linearSpeedMmps) {
        if (Math.abs(signedErrorMm) <= LINEAR_TOLERANCE_MM) {
            return 0.0;
        }
        double cmd = Range.clip(kpPerMm * signedErrorMm, -maxPower, maxPower);
        if (linearSpeedMmps < SETTLE_LINEAR_SPEED_MMPS && Math.abs(cmd) < minPower) {
            return Math.copySign(minPower, signedErrorMm);
        }
        return cmd;
    }

    private double computeRotationYaw(double errHeadingDeg, double headingVelDps, double maxTurnPower) {
        if (Math.abs(errHeadingDeg) <= ROTATION_TOLERANCE_DEG) {
            return 0.0;
        }
        double ccwEffort = (KP_TURN * errHeadingDeg) - (KD_TURN * headingVelDps);
        // driveMecanum yaw: positive = clockwise, negative = counter-clockwise
        double yaw = -Range.clip(ccwEffort, -maxTurnPower, maxTurnPower);
        if (Math.abs(headingVelDps) < 15.0 && Math.abs(yaw) < MIN_TURN_POWER) {
            return Math.copySign(MIN_TURN_POWER, -errHeadingDeg);
        }
        return yaw;
    }

    private double computeHeadingHoldYaw(double errHeadingDeg, double headingVelDps) {
        if (Math.abs(errHeadingDeg) <= 1.0) {
            return 0.0;
        }
        double ccwHold = (KP_HEADING_HOLD * errHeadingDeg) - (KD_TURN * headingVelDps);
        return -Range.clip(ccwHold, -MAX_HEADING_HOLD_POWER, MAX_HEADING_HOLD_POWER);
    }

    /**
     * Cancels any active maneuver and restores previous pod offsets if calibration was interrupted.
     */
    private void cancelActiveTest(String reason) {
        robot.stop();
        setDriveZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (activeTest == AutoTest.EDIT_OFFSETS) {
            lastResultTitleHtml = colorBold(COLOR_WARN, "Edit Offsets " + reason);
            lastResultDetailHtml = String.format(
                    Locale.US, "Kept offsets: X = %+.1f mm, Y = %+.1f mm", activeXOffsetMm, activeYOffsetMm);
            activeTest = AutoTest.NONE;
            isSettling = false;
        } else if (activeTest == AutoTest.AUTO_CALIBRATE_OFFSETS || activeTest == AutoTest.MANUAL_CALIBRATE_OFFSETS) {
            String label = (activeTest == AutoTest.MANUAL_CALIBRATE_OFFSETS) ? "Hand-Pivot " : "Auto-Offsets ";
            restoreBackupOffsets();
            lastResultTitleHtml = colorBold(COLOR_WARN, label + reason);
            lastResultDetailHtml = String.format(
                    Locale.US, "Restored offsets: X = %.1f mm, Y = %.1f mm", activeXOffsetMm, activeYOffsetMm);
            activeTest = AutoTest.NONE;
            isSettling = false;
        } else {
            finishMotionTest(reason);
        }
    }

    private void restoreBackupOffsets() {
        activeXOffsetMm = backupXOffsetMm;
        activeYOffsetMm = backupYOffsetMm;
        if (robot.pinpoint != null) {
            robot.pinpoint.setOffsets(activeXOffsetMm, activeYOffsetMm, DistanceUnit.MM);
        }
    }

    /**
     * Stops the drivetrain and formats the Driver Station result card in mm and degrees.
     */
    private void finishMotionTest(String outcome) {
        robot.stop();
        String badgeColor = "DONE".equals(outcome) ? COLOR_GOOD
                : (outcome.startsWith("CANCELLED") ? COLOR_WARN : COLOR_BAD);

        if (robot.pinpoint != null) {
            double endXMm = robot.pinpoint.getPosX(DistanceUnit.MM);
            double endYMm = robot.pinpoint.getPosY(DistanceUnit.MM);
            double endHeadingDeg = robot.pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);

            double dxFieldMm = endXMm - startXMm;
            double dyFieldMm = endYMm - startYMm;
            double startRad = Math.toRadians(startHeadingDeg);

            double movedFwdMm  = (dxFieldMm * Math.cos(startRad)) + (dyFieldMm * Math.sin(startRad));
            double movedLeftMm = (-dxFieldMm * Math.sin(startRad)) + (dyFieldMm * Math.cos(startRad));
            double movedHdgDeg = endHeadingDeg - startHeadingDeg;

            if (activeTest == AutoTest.VERIFY_OFFSETS && "DONE".equals(outcome)) {
                double endDriftMm = Math.hypot(dxFieldMm, dyFieldMm);
                verifyPeakDriftMm = Math.max(verifyPeakDriftMm, endDriftMm);

                String verdict;
                String verdictColor;
                if (verifyPeakDriftMm <= VERIFY_PASS_MAX_DRIFT_MM) {
                    verdict = "PASS — OFFSETS GREAT";
                    verdictColor = COLOR_GOOD;
                } else if (verifyPeakDriftMm <= VERIFY_WARN_MAX_DRIFT_MM) {
                    verdict = "OK — MINOR DRIFT/SLIP";
                    verdictColor = COLOR_WARN;
                } else {
                    verdict = String.format(Locale.US, "RE-TUNE (Est err ~%.0f mm)", verifyPeakDriftMm / 2.0);
                    verdictColor = COLOR_BAD;
                }

                lastResultTitleHtml = "Verify 360°: " + colorBold(verdictColor, verdict);
                lastResultDetailHtml = mono(String.format(
                        Locale.US,
                        "180°: %.1f mm | Peak: %.1f mm | End: %.1f mm",
                        verifyDrift180Mm, verifyPeakDriftMm, endDriftMm
                ));
            } else {
                lastResultTitleHtml = testDisplayLabel(activeTest) + " " + colorBold(badgeColor, "[" + outcome + "]");
                lastResultDetailHtml = mono(String.format(
                        Locale.US,
                        "ΔFwd %+.1f mm | ΔLeft %+.1f mm | ΔHdg %+.1f°",
                        movedFwdMm, movedLeftMm, movedHdgDeg
                ));
            }
        } else {
            lastResultTitleHtml = testDisplayLabel(activeTest) + " " + colorBold(badgeColor, "[" + outcome + "]");
            lastResultDetailHtml = "";
        }

        activeTest = AutoTest.NONE;
        isSettling = false;
    }

    /**
     * Renders clean INIT screen with pre-flight checklist while waiting for PLAY.
     */
    private void renderInitTelemetry() {
        telemetry.addLine(sectionHeader("PINPOINT TEST &amp; CALIBRATION"));
        if (robot.pinpoint == null) {
            telemetry.addLine("Sensor  : " + colorBold(COLOR_BAD, "NOT FOUND ('DeadWheelOdom')"));
            telemetry.addLine("Fix     : Check Pinpoint wiring &amp; Robot Config name.");
        } else {
            GoBildaPinpointDriver.DeviceStatus status = robot.pinpoint.getDeviceStatus();
            String sColor = (status == GoBildaPinpointDriver.DeviceStatus.READY) ? COLOR_GOOD : COLOR_WARN;
            telemetry.addLine("Sensor  : " + colorBold(sColor, status.toString())
                    + mono(String.format(Locale.US, " (%.0f Hz)", robot.pinpoint.getFrequency())));
            telemetry.addLine("Offsets : " + mono(String.format(
                    Locale.US, "X = %+.1f mm | Y = %+.1f mm", activeXOffsetMm, activeYOffsetMm)));
        }

        telemetry.addLine(sectionHeader("QUICK START"));
        telemetry.addLine("1. Keep robot still until Sensor says " + colorBold(COLOR_GOOD, "READY") + ".");
        telemetry.addLine("2. Press PLAY, then push by hand to verify:");
        telemetry.addLine("   " + mono("Forward → X increases | Left → Y increases"));
        telemetry.addLine("3. Press " + colorBold(COLOR_HEADER, "◀") + " to input offsets, or "
                + colorBold(COLOR_HEADER, "▶") + " to hand-calibrate.");
        telemetry.addLine("4. Press " + colorBold(COLOR_HEADER, "▼") + " to verify offsets.");
        telemetry.addLine("");
        telemetry.addLine(colorBold(COLOR_GOOD, "▶ Press PLAY when Sensor is READY"));
        telemetry.update();
    }

    /**
     * Renders structured, step-by-step Driver Station telemetry in mm during OpMode execution.
     */
    private void renderRunningTelemetry() {
        telemetry.addLine(sectionHeader("PINPOINT ODOMETRY SUITE (mm)"));

        // 1. Sensor & Active Offsets Header
        if (robot.pinpoint != null) {
            GoBildaPinpointDriver.DeviceStatus status = robot.pinpoint.getDeviceStatus();
            String sColor = (status == GoBildaPinpointDriver.DeviceStatus.READY) ? COLOR_GOOD
                    : (status == GoBildaPinpointDriver.DeviceStatus.CALIBRATING ? COLOR_WARN : COLOR_BAD);
            telemetry.addLine("Sensor  : " + colorBold(sColor, status.toString())
                    + mono(String.format(Locale.US, " (%.0f Hz)", robot.pinpoint.getFrequency())));
            telemetry.addLine("Offsets : " + mono(String.format(
                    Locale.US, "X = %+.1f mm | Y = %+.1f mm", activeXOffsetMm, activeYOffsetMm)));
        } else {
            telemetry.addLine("Sensor  : " + colorBold(COLOR_BAD, "NOT FOUND ('DeadWheelOdom')"));
        }

        // 2. Active Mode / Step-by-Step Guided View
        if (activeTest != AutoTest.NONE) {
            renderActiveTestCard();
        } else {
            telemetry.addLine("Mode    : " + colorBold(COLOR_GOOD, "IDLE") + " (Manual Joystick Drive)");
        }

        // 3. Live Pose Card (in mm) — omitted during offset editor to keep menu compact
        if (robot.pinpoint != null && activeTest != AutoTest.EDIT_OFFSETS) {
            Pose2D pose = robot.getPose();
            double unwrappedDeg = robot.pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);

            telemetry.addLine(sectionHeader("LIVE POSE"));
            telemetry.addLine(mono(String.format(
                    Locale.US, "X (Fwd) : %+8.1f mm  (%+6.2f in)",
                    pose.getX(DistanceUnit.MM), pose.getX(DistanceUnit.INCH))));
            telemetry.addLine(mono(String.format(
                    Locale.US, "Y (Left): %+8.1f mm  (%+6.2f in)",
                    pose.getY(DistanceUnit.MM), pose.getY(DistanceUnit.INCH))));
            telemetry.addLine(mono(String.format(
                    Locale.US, "Heading : %+8.2f°    (Total %+.1f°)",
                    pose.getHeading(AngleUnit.DEGREES), unwrappedDeg)));
            telemetry.addLine(mono(String.format(
                    Locale.US, "Ticks   : X = %d | Y = %d",
                    robot.pinpoint.getEncoderX(), robot.pinpoint.getEncoderY())));
        }

        // 4. Last Test Result & Copy-Paste Calibration Line (hidden during interactive calibration/editor)
        if (activeTest != AutoTest.MANUAL_CALIBRATE_OFFSETS && activeTest != AutoTest.EDIT_OFFSETS) {
            telemetry.addLine(sectionHeader("LAST RESULT"));
            telemetry.addLine(lastResultTitleHtml);
            if (!lastResultDetailHtml.isEmpty()) {
                telemetry.addLine(lastResultDetailHtml);
            }
            if (!calibratedCodeHint.isEmpty()) {
                telemetry.addLine(muted("Paste in RobotHardware.java:"));
                telemetry.addLine("<font color='" + COLOR_GOOD + "'><tt>" + calibratedCodeHint + "</tt></font>");
            }
        }

        // 5. Dynamic Control Guide (adapts automatically to PlayStation vs Logitech/Xbox controller)
        if (activeTest == AutoTest.NONE) {
            telemetry.addLine(sectionHeader("CONTROLS (" + controllerLayoutName() + ")"));
            telemetry.addLine(muted("Drive 1m  : ")
                    + mono(String.format(Locale.US, "%-2s Forward   | %-2s Backward", btnTop(), btnBottom())));
            telemetry.addLine(muted("Strafe 1m : ")
                    + mono(String.format(Locale.US, "%-2s Left      | %-2s Right", btnLeft(), btnRight())));
            telemetry.addLine(muted("Turn 360° : ")
                    + mono(String.format(Locale.US, "%-2s CW        | %-2s Counter-CW", btnRightBumper(), btnRightTrigger())));
            telemetry.addLine(muted("Offsets   : ")
                    + mono("◀ Edit | ▶ Hand-Pivot | ▲ Auto"));
            telemetry.addLine(muted("Check Fit : ")
                    + mono("▼ Verify 360° Spin-Drift"));
            telemetry.addLine(muted("Utility   : ")
                    + mono(String.format(Locale.US, "%-2s Stop      | %-2s Reset Pos &amp; IMU", btnLeftBumper(), btnLeftTrigger())));
        }

        telemetry.update();
    }

    /**
     * Renders step-by-step instructions and live metrics for whichever test is currently active.
     */
    private void renderActiveTestCard() {
        telemetry.addLine("Mode    : " + colorBold(COLOR_HEADER, "▶ " + testDisplayLabel(activeTest)));

        if (activeTest == AutoTest.EDIT_OFFSETS) {
            telemetry.addLine(sectionHeader("EDIT POD OFFSETS (mm)"));
            String xRow = mono(String.format(Locale.US, "X Offset (+Left/-Right): %+7.1f mm", editXOffsetMm));
            String yRow = mono(String.format(Locale.US, "Y Offset (+Fwd /-Back ): %+7.1f mm", editYOffsetMm));
            if (!editingYAxis) {
                telemetry.addLine(colorBold(COLOR_GOOD, "▶ ") + colorBold(COLOR_GOOD, xRow)
                        + colorBold(COLOR_WARN, " ◀"));
                telemetry.addLine(mono("  ") + yRow);
            } else {
                telemetry.addLine(mono("  ") + xRow);
                telemetry.addLine(colorBold(COLOR_GOOD, "▶ ") + colorBold(COLOR_GOOD, yRow)
                        + colorBold(COLOR_WARN, " ◀"));
            }

            String step10 = (editStepIndex == 0) ? colorBold(COLOR_HEADER, "[10 mm]")  : muted("10 mm");
            String step1  = (editStepIndex == 1) ? colorBold(COLOR_HEADER, "[1 mm]")   : muted("1 mm");
            String step01 = (editStepIndex == 2) ? colorBold(COLOR_HEADER, "[0.1 mm]") : muted("0.1 mm");
            telemetry.addLine("Step    : " + step10 + "   " + step1 + "   " + step01);

            double curStep = EDIT_STEP_SIZES_MM[editStepIndex];
            telemetry.addLine("• " + colorBold(COLOR_HEADER, mono("▲ / ▼"))
                    + mono(String.format(Locale.US, " : Adjust (%+.1f / %+.1f mm)", curStep, -curStep)));
            telemetry.addLine("• " + colorBold(COLOR_HEADER, mono("▶    "))
                    + mono(" : Switch between X and Y"));
            telemetry.addLine("• " + colorBold(COLOR_HEADER, mono(String.format(Locale.US, "%-5s", btnBottom())))
                    + mono(" : Cycle step (10 / 1 / 0.1 mm)"));
            telemetry.addLine(colorBold(COLOR_GOOD, "▶ Press D-Pad Left (◀) to SAVE &amp; APPLY"));
            telemetry.addLine(colorBold(COLOR_WARN, "✕ Press " + btnLeftBumper() + " to CANCEL"));
            return;
        }

        if (activeTest == AutoTest.MANUAL_CALIBRATE_OFFSETS) {
            telemetry.addLine(sectionHeader("HAND-PIVOT INSTRUCTIONS"));
            if (calibStage == CalibStage.ZEROING) {
                telemetry.addLine(colorBold(COLOR_WARN, "STEP 1: Hold robot still while zeroing..."));
                return;
            }

            if (calibTurnedDeg < MANUAL_MIN_TURN_DEG) {
                telemetry.addLine(colorBold(COLOR_WARN, "STEP 1: Spin robot BY HAND around its center"));
                telemetry.addLine("• Motors are in " + colorBold(COLOR_HEADER, "FLOAT") + " (free to push).");
                telemetry.addLine("• Keep chassis centered on the same tile square.");
                telemetry.addLine("• Turn at least " + colorBold(COLOR_WARN, "180°") + " (360°+ is best).");
            } else if (calibTurnedDeg < MANUAL_RECOMMENDED_TURN_DEG) {
                telemetry.addLine(colorBold(COLOR_HEADER, "STEP 2: Keep turning to 360°+, OR press ▶ to SAVE"));
                telemetry.addLine("• Keep chassis centered on the same tile square.");
            } else {
                telemetry.addLine(colorBold(COLOR_GOOD, "STEP 2: Goal reached! Press ▶ to SAVE &amp; APPLY"));
                telemetry.addLine("• You may keep turning or press ▶ now.");
            }

            telemetry.addLine("Progress: " + colorBold(COLOR_HEADER, buildProgressBar(activeProgress01))
                    + mono(String.format(Locale.US, " (%.0f° / 360°)", calibTurnedDeg)));
            telemetry.addLine("Samples : " + mono(String.format(Locale.US, "%d pts (1 every 2°)", calibSamplesMm.size())));
            if (!manualLivePreviewHtml.isEmpty()) {
                telemetry.addLine("Live Fit: " + manualLivePreviewHtml);
            }
            if (!manualHintHtml.isEmpty()) {
                telemetry.addLine(manualHintHtml);
            }
            telemetry.addLine(colorBold(COLOR_GOOD, "▶ Press D-Pad Right (▶) to SAVE &amp; APPLY"));
            telemetry.addLine(colorBold(COLOR_WARN, "✕ Press " + btnLeftBumper() + " to CANCEL (restores old offsets)"));
            return;
        }

        telemetry.addLine("Progress: " + colorBold(COLOR_HEADER, buildProgressBar(activeProgress01))
                + mono(String.format(Locale.US, " (%.1fs)", testTimer.seconds())));

        if (activeTest == AutoTest.AUTO_CALIBRATE_OFFSETS) {
            telemetry.addLine("Action  : " + colorBold(COLOR_WARN, "Hands off! Spinning 2 full turns (720°)..."));
            telemetry.addLine("Spin    : " + mono(String.format(
                    Locale.US, "%.0f° / %.0f° (%d pts)",
                    calibTurnedDeg, CALIB_TARGET_TURN_DEG, calibSamplesMm.size())));
        } else if (activeTest == AutoTest.VERIFY_OFFSETS) {
            telemetry.addLine("Action  : " + colorBold(COLOR_WARN, "Hands off! Checking 180° &amp; 360° drift..."));
            telemetry.addLine("Drift   : " + mono(String.format(
                    Locale.US, "Now %.1f mm | Peak %.1f mm | Rem %+.1f°",
                    verifyLiveDriftMm, verifyPeakDriftMm, remHeadingDeg)));
        } else {
            telemetry.addLine("Action  : " + colorBold(COLOR_WARN, "Hands off! Driving to target..."));
            telemetry.addLine("Remain  : " + mono(String.format(
                    Locale.US, "Fwd %+.0f mm | Left %+.0f mm | Hdg %+.1f°",
                    remForwardMm, remLeftMm, remHeadingDeg)));
        }
        telemetry.addLine(colorBold(COLOR_WARN, "▶▶ Press " + btnLeftBumper() + " or move any stick to STOP ◀◀"));
    }

    /* Dynamic Gamepad 1 button labels (PlayStation default vs Logitech/Xbox) */

    private boolean isXboxOrLogitechLayout() {
        Gamepad.Type type = gamepad1.type();
        return type == Gamepad.Type.LOGITECH_F310 || type == Gamepad.Type.XBOX_360;
    }

    private String controllerLayoutName() {
        return isXboxOrLogitechLayout() ? "LOGITECH / XBOX" : "PLAYSTATION";
    }

    private String btnTop()          { return isXboxOrLogitechLayout() ? "Y"  : "△"; }
    private String btnBottom()       { return isXboxOrLogitechLayout() ? "A"  : "✕"; }
    private String btnLeft()         { return isXboxOrLogitechLayout() ? "X"  : "□"; }
    private String btnRight()        { return isXboxOrLogitechLayout() ? "B"  : "○"; }
    private String btnRightBumper()  { return isXboxOrLogitechLayout() ? "RB" : "R1"; }
    private String btnRightTrigger() { return isXboxOrLogitechLayout() ? "RT" : "R2"; }
    private String btnLeftBumper()   { return isXboxOrLogitechLayout() ? "LB" : "L1"; }
    private String btnLeftTrigger()  { return isXboxOrLogitechLayout() ? "LT" : "L2"; }

    private String testDisplayLabel(AutoTest test) {
        switch (test) {
            case FORWARD_1M:               return "Forward 1000 mm (" + btnTop() + ")";
            case BACKWARD_1M:              return "Backward 1000 mm (" + btnBottom() + ")";
            case STRAFE_LEFT_1M:           return "Strafe Left 1000 mm (" + btnLeft() + ")";
            case STRAFE_RIGHT_1M:          return "Strafe Right 1000 mm (" + btnRight() + ")";
            case ROTATE_CW_360:            return "Rotate 360° CW (" + btnRightBumper() + ")";
            case ROTATE_CCW_360:           return "Rotate 360° CCW (" + btnRightTrigger() + ")";
            case VERIFY_OFFSETS:           return "Verify Offsets 360° (▼)";
            case AUTO_CALIBRATE_OFFSETS:   return "Auto-Find Offsets (▲)";
            case MANUAL_CALIBRATE_OFFSETS: return "Hand-Pivot Offsets (▶)";
            case EDIT_OFFSETS:             return "Edit Offsets (◀)";
            case NONE:
            default:                       return "IDLE (Manual Drive)";
        }
    }

    private static String buildProgressBar(double progress01) {
        double clamped = Range.clip(progress01, 0.0, 1.0);
        int filled = (int) Math.round(clamped * 10.0);
        StringBuilder bar = new StringBuilder("[");
        for (int i = 0; i < 10; i++) {
            bar.append(i < filled ? '█' : '░');
        }
        bar.append(String.format(Locale.US, "] %3d%%", (int) Math.round(clamped * 100.0)));
        return mono(bar.toString());
    }

    private static String sectionHeader(String title) {
        return "<b><font color='" + COLOR_HEADER + "'>━━ " + title + " ━━</font></b>";
    }

    private static String colorBold(String hexColor, String text) {
        return "<b><font color='" + hexColor + "'>" + text + "</font></b>";
    }

    private static String muted(String text) {
        return "<font color='" + COLOR_MUTED + "'>" + text.replace(" ", "&nbsp;") + "</font>";
    }

    private static String mono(String text) {
        return "<tt>" + text.replace(" ", "&nbsp;") + "</tt>";
    }
}
