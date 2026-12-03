package org.firstinspires.ftc.teamcode.team5709.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/** Sticks drive the wheels, R2 runs testMotor, Cross resets its encoder. */
@TeleOp(name = "Motor Test", group = "5709/Tests")
public class MotorTest extends LinearOpMode {
    private static final double MAX_MOTOR_POWER = 0.5;
    private static final double MAX_DRIVE_SPEED = 1.5;
    private static final double STICK_DEADZONE = 0.05;

    private DcMotorEx testMotor = null;

    private DcMotor leftFrontWheel = null;
    private DcMotor rightFrontWheel = null;
    private DcMotor leftBackWheel = null;
    private DcMotor rightBackWheel = null;

    private double applyDeadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0 : value;
    }

    private void initialize() {
        testMotor = hardwareMap.get(DcMotorEx.class, "testMotor");
        testMotor.setDirection(DcMotor.Direction.FORWARD);
        testMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        testMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        testMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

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
        leftFrontWheel.setPower((y + x + rx) / denominator * MAX_DRIVE_SPEED);
        leftBackWheel.setPower((y - x + rx) / denominator * MAX_DRIVE_SPEED);
        rightFrontWheel.setPower((y - x - rx) / denominator * MAX_DRIVE_SPEED);
        rightBackWheel.setPower((y + x - rx) / denominator * MAX_DRIVE_SPEED);
    }

    private void moveMotor() {
        double trigger = applyDeadzone(gamepad1.right_trigger);
        testMotor.setPower(trigger * MAX_MOTOR_POWER);

        if (gamepad1.cross) {
            testMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            testMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        telemetry.addData("Motor power", "%.2f", trigger * MAX_MOTOR_POWER);
        telemetry.addData("Encoder position", testMotor.getCurrentPosition());
        telemetry.addData("Motor current (amps)", "%.2f", testMotor.getCurrent(CurrentUnit.AMPS));
        telemetry.update();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initialize();
        waitForStart();

        while (opModeIsActive()) {
            driveWheels();
            moveMotor();
        }
    }

}
