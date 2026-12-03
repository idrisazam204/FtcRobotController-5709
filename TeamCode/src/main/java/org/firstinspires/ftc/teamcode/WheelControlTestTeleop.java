package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name="WheelControlTestTeleop", group="DriveTest")
public class WheelControlTestTeleop extends LinearOpMode {
    private static final double MAX_DRIVE_SPEED = 0.5;
    private static final double STICK_DEADZONE = 0.05;
    private static final double WHEEL_CHECK_POWER = 0.3;

    private DcMotor leftFrontWheel = null;
    private DcMotor rightFrontWheel = null;
    private DcMotor rightBackWheel = null;
    private DcMotor leftBackWheel = null;

    private double applyDeadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0 : value;
    }

    public void runOpMode() {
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

        waitForStart();

        while (opModeIsActive()) {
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
            double frontLeftPower = (y + x + rx) / denominator * MAX_DRIVE_SPEED;
            double backLeftPower = (y - x + rx) / denominator * MAX_DRIVE_SPEED;
            double frontRightPower = (y - x - rx) / denominator * MAX_DRIVE_SPEED;
            double backRightPower = (y + x - rx) / denominator * MAX_DRIVE_SPEED;

            // SQUARE = front left    TRIANGLE = front right
            // CROSS  = back left     CIRCLE   = back right
            boolean wheelCheck = gamepad1.square || gamepad1.triangle || gamepad1.cross || gamepad1.circle;
            if (wheelCheck) {
                frontLeftPower = gamepad1.square ? WHEEL_CHECK_POWER : 0;
                frontRightPower = gamepad1.triangle ? WHEEL_CHECK_POWER : 0;
                backLeftPower = gamepad1.cross ? WHEEL_CHECK_POWER : 0;
                backRightPower = gamepad1.circle ? WHEEL_CHECK_POWER : 0;
            }

            leftFrontWheel.setPower(frontLeftPower);
            leftBackWheel.setPower(backLeftPower);
            rightFrontWheel.setPower(frontRightPower);
            rightBackWheel.setPower(backRightPower);

            telemetry.addData("Mode", wheelCheck ? "WHEEL CHECK" : "Driving");
            telemetry.addData("Front left / right", "%.2f / %.2f", frontLeftPower, frontRightPower);
            telemetry.addData("Back left / right", "%.2f / %.2f", backLeftPower, backRightPower);
            telemetry.update();
        }
    }
}
