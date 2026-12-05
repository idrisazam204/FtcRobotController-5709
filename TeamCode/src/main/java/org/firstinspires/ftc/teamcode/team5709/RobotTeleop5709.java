package org.firstinspires.ftc.teamcode.team5709;

import androidx.core.math.MathUtils;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

/**
 * Controls (gamepad 1):
 *   Left stick   - drive forward / back / left / right
 *   Right stick  - turn
 *   R2 / L2      - motor forward / reverse
 *   Cross        - reset motor encoder
 *   R1 / L1      - servo faster forward / reverse
 *   Square       - stop servo
 *   Triangle     - flywheel on / off
 *   Dpad left    - flywheel slow stop
 */
@TeleOp(name = "5709 Robot TeleOp", group = "5709/Teleop")
public class RobotTeleop5709 extends LinearOpMode {
    private static final double MAX_DRIVE_SPEED = 0.4;
    private static final double DRIVE_RAMP_PER_SEC = 1.5;
    private static final double MAX_MOTOR_POWER = 0.5;
    private static final double SERVO_SPEED_PER_SEC = 0.5;
    private static final double STICK_DEADZONE = 0.05;
    private static final double CENTERED_DEGREES = 5.0;
    private static final double FLYWHEEL_POWER = 0.7;
    private static final double FLYWHEEL_STOP_SECONDS = 2.0;
    private static final double FLYWHEEL_TICKS_PER_REV = 28 * 1.0;

    private DcMotor leftFrontWheel = null;
    private DcMotor rightFrontWheel = null;
    private DcMotor leftBackWheel = null;
    private DcMotor rightBackWheel = null;
    private final double[] wheelPowers = new double[4];
    private final ElapsedTime driveTimer = new ElapsedTime();

    private DcMotorEx testMotor = null;

    private DcMotorEx flywheel = null;
    private boolean flywheelOn = false;
    private boolean flywheelButtonHeld = false;
    private double flywheelPower = 0;
    private boolean flywheelSlowStopping = false;
    private final ElapsedTime flywheelTimer = new ElapsedTime();

    private CRServo testServo = null;
    private double servoPower = 0;
    private final ElapsedTime servoTimer = new ElapsedTime();

    private AprilTagProcessor aprilTag = null;
    private VisionPortal visionPortal = null;

    private double applyDeadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0 : value;
    }

    private void loadHardwareMap() {
        leftFrontWheel = hardwareMap.get(DcMotor.class, "leftFrontWheel");
        rightFrontWheel = hardwareMap.get(DcMotor.class, "rightFrontWheel");
        leftBackWheel = hardwareMap.get(DcMotor.class, "leftBackWheel");
        rightBackWheel = hardwareMap.get(DcMotor.class, "rightBackWheel");

        for (DcMotor motor : new DcMotor[] {leftFrontWheel, rightFrontWheel, leftBackWheel, rightBackWheel}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        leftFrontWheel.setDirection(DcMotor.Direction.REVERSE);
        rightFrontWheel.setDirection(DcMotor.Direction.FORWARD);
        rightBackWheel.setDirection(DcMotor.Direction.FORWARD);
        leftBackWheel.setDirection(DcMotor.Direction.REVERSE);

        testMotor = hardwareMap.tryGet(DcMotorEx.class, "testMotor");
        if (testMotor != null) {
            testMotor.setDirection(DcMotor.Direction.FORWARD);
            testMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            testMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            testMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        flywheel = hardwareMap.tryGet(DcMotorEx.class, "flywheel");
        if (flywheel != null) {
            flywheel.setDirection(DcMotor.Direction.REVERSE);
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        testServo = hardwareMap.tryGet(CRServo.class, "testServo");
        if (testServo != null) {
            testServo.setDirection(CRServo.Direction.FORWARD);
        }

        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, "Webcam 1");
        if (webcam != null) {
            aprilTag = AprilTagProcessor.easyCreateWithDefaults();
            visionPortal = VisionPortal.easyCreateWithDefaults(webcam, aprilTag);
        }
    }

    private void driveWheels() {
        double y = applyDeadzone(-gamepad1.left_stick_y);
        double x = applyDeadzone(gamepad1.left_stick_x);
        double rx = applyDeadzone(gamepad1.right_stick_x);
        if (Math.abs(y) >= Math.abs(x)) {
            x = 0;
        } else {
            y = 0;
        }
        if (x != 0 || y != 0) {
            rx = 0;
        }

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        double[] targets = {
                (y + x + rx) / denominator * MAX_DRIVE_SPEED,
                (y - x + rx) / denominator * MAX_DRIVE_SPEED,
                (y + x - rx) / denominator * MAX_DRIVE_SPEED,
                (y - x - rx) / denominator * MAX_DRIVE_SPEED
        };

        double maxStep = DRIVE_RAMP_PER_SEC * driveTimer.seconds();
        driveTimer.reset();
        for (int i = 0; i < 4; i++) {
            wheelPowers[i] += MathUtils.clamp(targets[i] - wheelPowers[i], -maxStep, maxStep);
        }

        leftFrontWheel.setPower(wheelPowers[0]);
        leftBackWheel.setPower(wheelPowers[1]);
        rightFrontWheel.setPower(wheelPowers[2]);
        rightBackWheel.setPower(wheelPowers[3]);
    }

    private void moveMotor() {
        if (testMotor == null) {
            telemetry.addData("Motor", "not configured");
            return;
        }

        double power = (applyDeadzone(gamepad1.right_trigger) - applyDeadzone(gamepad1.left_trigger)) * MAX_MOTOR_POWER;
        testMotor.setPower(power);

        if (gamepad1.cross) {
            testMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            testMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        telemetry.addData("Motor power", "%.2f", power);
        telemetry.addData("Motor encoder", testMotor.getCurrentPosition());
        telemetry.addData("Motor current (amps)", "%.2f", testMotor.getCurrent(CurrentUnit.AMPS));
    }

    private void runFlywheel() {
        if (flywheel == null) {
            telemetry.addData("Flywheel", "not configured");
            return;
        }

        if (gamepad1.triangle && !flywheelButtonHeld) {
            flywheelOn = !flywheelOn;
            flywheelSlowStopping = false;
        }
        flywheelButtonHeld = gamepad1.triangle;

        if (gamepad1.dpad_left && flywheelOn) {
            flywheelOn = false;
            flywheelSlowStopping = true;
        }

        double step = FLYWHEEL_POWER / FLYWHEEL_STOP_SECONDS * flywheelTimer.seconds();
        flywheelTimer.reset();
        if (flywheelOn) {
            flywheelPower = FLYWHEEL_POWER;
        } else if (flywheelSlowStopping) {
            flywheelPower = Math.max(0, flywheelPower - step);
        } else {
            flywheelPower = 0;
        }
        flywheel.setPower(flywheelPower);

        telemetry.addData("Flywheel", flywheelOn ? "ON" : "OFF");
        telemetry.addData("Flywheel RPM", "%.0f", flywheel.getVelocity() / FLYWHEEL_TICKS_PER_REV * 60);
    }

    private void moveServo() {
        if (testServo == null) {
            telemetry.addData("Servo", "not configured");
            return;
        }

        if (gamepad1.square) {
            servoPower = 0;
        } else {
            double input = 0;
            if (gamepad1.right_bumper) {
                input += 1;
            }
            if (gamepad1.left_bumper) {
                input -= 1;
            }
            servoPower = MathUtils.clamp(servoPower + input * SERVO_SPEED_PER_SEC * servoTimer.seconds(), -1, 1);
        }
        servoTimer.reset();
        testServo.setPower(servoPower);

        telemetry.addData("Servo power", "%.2f", servoPower);
    }

    private void showAprilTags() {
        if (aprilTag == null) {
            telemetry.addData("Webcam", "not configured");
            return;
        }

        telemetry.addData("AprilTags seen", aprilTag.getDetections().size());
        for (AprilTagDetection detection : aprilTag.getDetections()) {
            if (detection.metadata == null) {
                telemetry.addLine(String.format("Tag %d (unknown)", detection.id));
                continue;
            }
            String direction;
            if (detection.ftcPose.bearing > CENTERED_DEGREES) {
                direction = "LEFT";
            } else if (detection.ftcPose.bearing < -CENTERED_DEGREES) {
                direction = "RIGHT";
            } else {
                direction = "CENTERED";
            }
            telemetry.addLine(String.format("Tag %d: %.1f in, %s", detection.id, detection.ftcPose.range, direction));
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        loadHardwareMap();

        telemetry.addData("Motor", testMotor != null ? "found" : "not configured");
        telemetry.addData("Flywheel", flywheel != null ? "found" : "not configured");
        telemetry.addData("Servo", testServo != null ? "found" : "not configured");
        telemetry.addData("Webcam", visionPortal != null ? "found" : "not configured");
        telemetry.addData("Status", "Ready - press Start");
        telemetry.update();
        waitForStart();
        servoTimer.reset();
        driveTimer.reset();

        while (opModeIsActive()) {
            driveWheels();
            moveMotor();
            runFlywheel();
            moveServo();
            showAprilTags();
            telemetry.update();
        }

        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
