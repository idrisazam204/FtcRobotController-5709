package org.firstinspires.ftc.teamcode.team5709.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/** Spins all four wheels with the left stick to check motor directions. */
@TeleOp(name = "Drivetrain Motor Direction", group = "5709/Tests")
public class DrivetrainDirectionTest extends LinearOpMode {
    private static final double MAX_DRIVE_SPEED = 0.7;

    private DcMotorEx leftBack      = null;
    private DcMotorEx rightBack     = null;
    private DcMotorEx leftFront     = null;
    private DcMotorEx rightFront    = null;

    private void loadHardwareMap() {
        leftBack    = hardwareMap.get(DcMotorEx.class, "leftBackWheel");
        rightBack   = hardwareMap.get(DcMotorEx.class, "rightBackWheel");
        leftFront   = hardwareMap.get(DcMotorEx.class, "leftFrontWheel");
        rightFront  = hardwareMap.get(DcMotorEx.class, "rightFrontWheel");

        leftBack    .setDirection(DcMotor.Direction.FORWARD);
        rightBack   .setDirection(DcMotor.Direction.FORWARD);
        leftFront   .setDirection(DcMotor.Direction.FORWARD);
        rightFront  .setDirection(DcMotor.Direction.FORWARD);
    }

    private void driveMotors() {
        double drive = gamepad1.left_stick_y * MAX_DRIVE_SPEED;
        leftBack    .setPower(drive);
        rightBack   .setPower(drive);
        leftFront   .setPower(drive);
        rightFront  .setPower(drive);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        waitForStart();
        loadHardwareMap();
        while (opModeIsActive()) {
            driveMotors();
        }
    }

}