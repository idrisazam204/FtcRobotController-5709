package org.firstinspires.ftc.teamcode.team5709.tests;

import androidx.core.math.MathUtils;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

/** testServo must be configured as a Continuous Rotation Servo. R1 / L1 speed it up forward / reverse, Square stops it. */
@TeleOp(name = "Servo Position Test", group = "5709/Tests")
public class ServoPositionTest extends LinearOpMode {
    private static final double SERVO_SPEED_PER_SEC = 0.5;

    private double servoPower = 0;

    private CRServo testServo = null;
    private final ElapsedTime loopTimer = new ElapsedTime();

    private void initialize() {
        testServo = hardwareMap.get(CRServo.class, "testServo");
        testServo.setDirection(CRServo.Direction.FORWARD);
    }

    private void moveServo() {
        double input = 0;
        if (gamepad1.right_bumper) {
            input += 1;
        }
        if (gamepad1.left_bumper) {
            input -= 1;
        }
        double speedMod = input * SERVO_SPEED_PER_SEC * loopTimer.seconds();
        loopTimer.reset();
        servoPower = MathUtils.clamp(servoPower + speedMod, -1, 1);
        testServo.setPower(servoPower);
    }

    private void stopServo() {
        servoPower = 0;
        testServo.setPower(servoPower);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initialize();
        waitForStart();
        loopTimer.reset();

        while (opModeIsActive()) {
            if (gamepad1.x) {
                stopServo();
                loopTimer.reset();
            } else {
                moveServo();
            }

            telemetry.addData("Servo power", "%.2f", servoPower);
            telemetry.addData("X pressed", gamepad1.x);
            telemetry.update();
        }
    }

}
