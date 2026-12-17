package org.firstinspires.ftc.teamcode.blockheads.robot2;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/*
 * BB2: Wheel Test. Run this FIRST, with the robot up on blocks (wheels off the floor).
 *
 * It proves two things before any driving code is trusted:
 *   1. The wheel names in the Robot Configuration match what the code expects.
 *   2. Every wheel spins the right way for "robot forward".
 *
 * Hold a button to spin ONE wheel forward at 30% power:
 *   X = front left     Y = front right
 *   A = back left      B = back right
 * Hold D-pad UP to spin ALL FOUR forward together. The robot should roll FORWARD (toward the
 * front, the end with the intake).
 *
 * For each wheel, look at which way it turns when you hold its button:
 *   - If it turns so the robot would go BACKWARD, flip that wheel's direction in
 *     BB2FieldCentricDrive.java (LEFT_DIRECTION / RIGHT_DIRECTION) and in here.
 *   - If the WRONG wheel spins, the names are swapped in the Robot Configuration.
 * The tick counts on the screen go UP when a wheel spins forward. If one goes DOWN while the wheel
 * turns the right way, its encoder is wired backwards.
 *
 * Do it on blocks or in a pit area. Keep hands and hair away from the wheels.
 */
@TeleOp(name = "BB2: Wheel Test", group = "BB2")
public class BB2WheelTest extends OpMode {

    private static final double TEST_POWER = 0.3;

    private DcMotorEx frontLeft, frontRight, backLeft, backRight;

    @Override
    public void init() {
        // The names and directions are the same ones BB2FieldCentricDrive uses.
        frontLeft = hardwareMap.get(DcMotorEx.class, BB2FieldCentricDrive.FRONT_LEFT);
        frontRight = hardwareMap.get(DcMotorEx.class, BB2FieldCentricDrive.FRONT_RIGHT);
        backLeft = hardwareMap.get(DcMotorEx.class, BB2FieldCentricDrive.BACK_LEFT);
        backRight = hardwareMap.get(DcMotorEx.class, BB2FieldCentricDrive.BACK_RIGHT);
        frontLeft.setDirection(BB2FieldCentricDrive.LEFT_DIRECTION);
        backLeft.setDirection(BB2FieldCentricDrive.LEFT_DIRECTION);
        frontRight.setDirection(BB2FieldCentricDrive.RIGHT_DIRECTION);
        backRight.setDirection(BB2FieldCentricDrive.RIGHT_DIRECTION);
        for (DcMotorEx motor : new DcMotorEx[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        telemetry.addLine("Robot on blocks? Press START, then hold X / Y / A / B to spin one wheel.");
        telemetry.update();
    }

    @Override
    public void loop() {
        boolean all = gamepad1.dpad_up;
        frontLeft.setPower(all || gamepad1.x ? TEST_POWER : 0);
        frontRight.setPower(all || gamepad1.y ? TEST_POWER : 0);
        backLeft.setPower(all || gamepad1.a ? TEST_POWER : 0);
        backRight.setPower(all || gamepad1.b ? TEST_POWER : 0);

        telemetry.addLine("Hold X=front left  Y=front right  A=back left  B=back right  D-pad up=all");
        telemetry.addData("Front left ticks", frontLeft.getCurrentPosition());
        telemetry.addData("Front right ticks", frontRight.getCurrentPosition());
        telemetry.addData("Back left ticks", backLeft.getCurrentPosition());
        telemetry.addData("Back right ticks", backRight.getCurrentPosition());
        telemetry.update();
    }

    @Override
    public void stop() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }
}
