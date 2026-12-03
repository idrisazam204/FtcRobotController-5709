package org.firstinspires.ftc.teamcode.team5709;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/** Drives straight forward a short distance and stops. */
@Autonomous(name = "5709 Auto", group = "5709")
public class Auto5709 extends LinearOpMode {
    private static final double DRIVE_POWER = 0.3;
    private static final double DRIVE_SECONDS = 1.0;

    private DcMotor leftFrontWheel = null;
    private DcMotor rightFrontWheel = null;
    private DcMotor leftBackWheel = null;
    private DcMotor rightBackWheel = null;

    private final ElapsedTime runtime = new ElapsedTime();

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
    }

    private void setDrivePower(double power) {
        leftFrontWheel.setPower(power);
        rightFrontWheel.setPower(power);
        leftBackWheel.setPower(power);
        rightBackWheel.setPower(power);
    }

    private void driveStraight(double power, double seconds) {
        runtime.reset();
        setDrivePower(power);
        while (opModeIsActive() && runtime.seconds() < seconds) {
            telemetry.addData("Step", "Driving straight");
            telemetry.addData("Time", "%.1f / %.1f s", runtime.seconds(), seconds);
            telemetry.update();
        }
        setDrivePower(0);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        loadHardwareMap();

        telemetry.addData("Status", "Ready - press Start");
        telemetry.update();
        waitForStart();
        driveStraight(DRIVE_POWER, DRIVE_SECONDS);

        telemetry.addData("Status", "Done");
        telemetry.update();
    }
}
