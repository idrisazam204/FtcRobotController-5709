package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;


@TeleOp(name = "final teleop", group = "first")
public class Teleop5709 extends LinearOpMode {
    private ElapsedTime runtime = new ElapsedTime();

    //Motor Declarations
    private DcMotorEx leftBack = null;
    private DcMotorEx rightBack = null;

    private DcMotorEx leftFront = null;
    private DcMotorEx rightFront = null;

    private DcMotorEx bucketExtender = null;
    private DcMotorEx intakeExtender = null;

    private Servo bucketServo = null;
    private Servo clawRotateServo = null;

    private CRServo clawServo = null;

    private DcMotorEx flywheel = null;
    private boolean flywheelOn = false;
    private boolean flywheelButtonHeld = false;
    private static final double FLYWHEEL_POWER = 0.7;
    private static final double FLYWHEEL_STOP_SECONDS = 2.0;
    private double flywheelPower = 0;
    private boolean flywheelSlowStopping = false;
    private final ElapsedTime flywheelTimer = new ElapsedTime();
    private static final double MAX_DRIVE_SPEED = 0.4;
    private static final double DRIVE_RAMP_PER_SEC = 1.5;
    private static final double STICK_DEADZONE = 0.05;
    private final double[] wheelPowers = new double[4];
    private final ElapsedTime driveTimer = new ElapsedTime();
    private static final double FLYWHEEL_TICKS_PER_REV = 28 * 1.0;

    private static final int LINEAR_EXTENDER_MIN = 0;
    private static final int LINEAR_EXTENDER_MAX = 40000;
    private static final int LINEAR_EXTENDER_CHANGE_RATE = 30;

    private int bucketExtenderPosition = 0;
    private int bucketExtenderOriginalPosition = 0;

    public void runOpMode() throws InterruptedException {
//        try {
            //Telemetry Initialization ################################################################
            telemetry.setAutoClear(false);

            Telemetry.Item timeVal = telemetry.addData("Elapsed Time:", runtime);
            //------------------------------------------------------
            Telemetry.Item SPACER1 = telemetry.addData("---------------------", "-");
            //------------------------------------------------------
            Telemetry.Item G1LYText = telemetry.addData("G1 LY Val:", "-");
            Telemetry.Item G1LXText = telemetry.addData("G1 LX Val:", "-");
            Telemetry.Item G1RXText = telemetry.addData("G1 RX Val:", "-");
            //------------------------------------------------------
            Telemetry.Item SPACER5 = telemetry.addData("---------------------", "-");
            //------------------------------------------------------
            Telemetry.Item G2LYText = telemetry.addData("G2 LY Val:", "-");
            Telemetry.Item G2RYText = telemetry.addData("G2 RY Val:", "-");
            Telemetry.Item G2LTText = telemetry.addData("G2 LTrigger Val:", "-");
            Telemetry.Item G2RTText = telemetry.addData("G2 RTrigger Val:", "-");
            Telemetry.Item BucketTargetText = telemetry.addData("Bucket Encoder Target: ", "-");
            Telemetry.Item BucketEncoderText = telemetry.addData("Bucket Encoder Value: ", "-");
            Telemetry.Item FlywheelText = telemetry.addData("Flywheel:", "-");
            //##########################################################################################

            //Motor Initialization #####################################################################
            leftBack = hardwareMap.get(DcMotorEx.class, "leftBackWheel");
            rightBack = hardwareMap.get(DcMotorEx.class, "rightBackWheel");
            leftFront = hardwareMap.get(DcMotorEx.class, "leftFrontWheel");
            rightFront = hardwareMap.get(DcMotorEx.class, "rightFrontWheel");

            leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

            leftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            rightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

            bucketExtender = hardwareMap.get(DcMotorEx.class, "bucketExtenderMotor");
            leftBack.setDirection(DcMotorEx.Direction.REVERSE);
            rightBack.setDirection(DcMotorEx.Direction.FORWARD);
            rightFront.setDirection(DcMotorEx.Direction.FORWARD);
            leftFront.setDirection(DcMotorEx.Direction.REVERSE);

            bucketExtenderPosition = bucketExtenderOriginalPosition = bucketExtender.getCurrentPosition();
            bucketExtender.setTargetPosition(bucketExtender.getCurrentPosition());
            bucketExtender.setMode(DcMotor.RunMode.RUN_TO_POSITION);

            bucketServo = hardwareMap.get(Servo.class, "bucketServo");
            bucketServo.setPosition(0);

            flywheel = hardwareMap.tryGet(DcMotorEx.class, "flywheel");
            if (flywheel != null) {
                flywheel.setDirection(DcMotor.Direction.REVERSE);
                flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            telemetry.addData("Status:", "Initalized");
            waitForStart();
            runtime.reset();
            driveTimer.reset();
            while (opModeIsActive()) {
                // Velocity Vars
                double leftBackVelocity = leftBack.getVelocity();
                double rightBackVelocity = rightBack.getVelocity();
                double leftFrontVelocity = leftFront.getVelocity();
                double rightFrontVelocity = rightFront.getVelocity();

                //Inputs
                double G1LY = -gamepad1.left_stick_y;
                double G1LX = gamepad1.left_stick_x;
                double G1RX = gamepad1.right_stick_x;

                double G2LY = -gamepad2.left_stick_y;
                double G2RY = -gamepad2.right_stick_y;
                double lTrigger = gamepad2.left_trigger;
                double rTrigger = gamepad2.right_trigger;


                //Target Setting;
                double y = Math.abs(G1LY) < STICK_DEADZONE ? 0 : G1LY;
                double x = Math.abs(G1LX) < STICK_DEADZONE ? 0 : G1LX;
                double rx = Math.abs(G1RX) < STICK_DEADZONE ? 0 : G1RX;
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
                    wheelPowers[i] += Math.max(-maxStep, Math.min(maxStep, targets[i] - wheelPowers[i]));
                }

                //Power Setting
                leftFront.setPower(wheelPowers[0]);
                leftBack.setPower(wheelPowers[1]);
                rightFront.setPower(wheelPowers[2]);
                rightBack.setPower(wheelPowers[3]);

                if(gamepad1.x){
                    bucketServo.setPosition(0);
                }
                else if (gamepad1.y){
                    bucketServo.setPosition(1);
                }

                if (gamepad1.dpad_up) {
                    bucketExtenderPosition += LINEAR_EXTENDER_CHANGE_RATE;
                } else if (gamepad1.dpad_down) {
                    bucketExtenderPosition -= LINEAR_EXTENDER_CHANGE_RATE;
                }

                if (bucketExtenderPosition > (bucketExtenderOriginalPosition + LINEAR_EXTENDER_MAX)) {
                    bucketExtenderPosition = (bucketExtenderOriginalPosition + LINEAR_EXTENDER_MAX);
                }
                if (bucketExtenderPosition < (bucketExtenderOriginalPosition + LINEAR_EXTENDER_MIN)) {
                    bucketExtenderPosition = (bucketExtenderOriginalPosition + LINEAR_EXTENDER_MIN);
                }

                bucketExtender.setPower(1);
                bucketExtender.setTargetPosition(bucketExtenderPosition);

                if (flywheel != null) {
                    if (gamepad1.b && !flywheelButtonHeld) {
                        flywheelOn = !flywheelOn;
                        flywheelSlowStopping = false;
                    }
                    flywheelButtonHeld = gamepad1.b;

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
                }

                //Telemetry Updates
                timeVal.setValue(getRuntime());
                G1LYText.setValue(G1LY);
                G1LXText.setValue(G1LX);
                G1RXText.setValue(G1RX);

                G2LYText.setValue(G2LY);
                G2RYText.setValue(G2RY);
                G2RTText.setValue(rTrigger);
                G2LTText.setValue(lTrigger);
                BucketTargetText.setValue(bucketExtenderPosition);
                BucketEncoderText.setValue(bucketExtender.getCurrentPosition());
                FlywheelText.setValue(flywheel == null ? "not configured"
                        : String.format("%s, %.0f RPM", flywheelOn ? "ON" : "OFF", flywheel.getVelocity() / FLYWHEEL_TICKS_PER_REV * 60));
                telemetry.update();

            }
//        } catch (Exception ignored) {


    }
}
