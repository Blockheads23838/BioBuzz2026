package org.firstinspires.ftc.teamcode.blockheads.robot2;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.blockheads.learn.HeadingHold;

/*
 * BB2: Field-Centric Drive. A drive-only TeleOp for BB2 (the mecanum Strafer robot).
 *
 * FIELD-CENTRIC means the stick moves the robot in directions on the FIELD, not directions on
 * the robot. Push the left stick UP and the robot goes AWAY from you, even if it is facing
 * sideways. That makes lining up much easier.
 *
 * HEADING HOLD: when you let go of the turn stick, the robot keeps facing the way it was facing,
 * so it does not drift around while you drive or when it gets bumped.
 *
 * Controls (gamepad 1):
 *   Left stick   = move (field-centric)
 *   Right stick X = turn
 *   Back button  = "this way is forward now" (do it with the robot facing AWAY from you)
 *   Y            = heading hold on / off (starts ON)
 *   Left bumper  = slow mode (hold it: 40% speed, good for lining up)
 *
 * FIRST RUN (robot on blocks, then on the floor): run "BB2: Wheel Test" first. It proves the wheel
 * names and directions. Then on the INIT screen of this program, turn the robot LEFT by hand:
 * the heading must go UP. If it goes down, or does not change, fix HUB_LOGO / HUB_USB below.
 *
 * This drives only. It does not run the shooter, intake or servos.
 */
@TeleOp(name = "BB2: Field-Centric Drive", group = "BB2")
public class BB2FieldCentricDrive extends OpMode {

    // Robot Configuration names. If yours are different, change these four lines.
    static final String FRONT_LEFT = "front_left_drive";
    static final String FRONT_RIGHT = "front_right_drive";
    static final String BACK_LEFT = "back_left_drive";
    static final String BACK_RIGHT = "back_right_drive";

    // The motors on the left side face the other way from the right side, so one side is
    // reversed. This is the usual goBILDA Strafer setup. BB2: Wheel Test tells you if it is wrong.
    static final DcMotor.Direction LEFT_DIRECTION = DcMotor.Direction.REVERSE;
    static final DcMotor.Direction RIGHT_DIRECTION = DcMotor.Direction.FORWARD;

    // How the Control Hub sits on the robot. TODO(robot): these two are a first guess (REV logo
    // facing up, USB ports facing the front). Check them on the INIT screen as described above.
    static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.UP;
    static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    static final double SLOW_MODE_SCALE = 0.4;

    private DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private IMU imu;
    private final HeadingHold hold = new HeadingHold();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private boolean holdOn = true;
    private boolean yWasDown = false;

    @Override
    public void init() {
        frontLeft = hardwareMap.get(DcMotorEx.class, FRONT_LEFT);
        frontRight = hardwareMap.get(DcMotorEx.class, FRONT_RIGHT);
        backLeft = hardwareMap.get(DcMotorEx.class, BACK_LEFT);
        backRight = hardwareMap.get(DcMotorEx.class, BACK_RIGHT);
        frontLeft.setDirection(LEFT_DIRECTION);
        backLeft.setDirection(LEFT_DIRECTION);
        frontRight.setDirection(RIGHT_DIRECTION);
        backRight.setDirection(RIGHT_DIRECTION);

        // BRAKE makes the wheels resist being pushed when the power is 0.
        for (DcMotorEx motor : new DcMotorEx[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // The IMU needs to know how the hub is mounted so "heading" means how the ROBOT is turned.
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
        imu.resetYaw();
    }

    // Runs again and again after INIT, before START: a place to check the heading by hand.
    @Override
    public void init_loop() {
        telemetry.addLine("Turn the robot LEFT by hand: the heading must go UP.");
        telemetry.addData("Heading", "%.1f deg", Math.toDegrees(heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        // Whatever way the robot faces now counts as "forward".
        imu.resetYaw();
        hold.setTarget(0);
        loopTimer.reset();
    }

    @Override
    public void loop() {
        double dt = loopTimer.seconds();   // time since the last loop (the heading hold needs it)
        loopTimer.reset();

        // Back = "this way is forward now". Y = heading hold on/off (counted once per press).
        if (gamepad1.back) {
            imu.resetYaw();
            hold.setTarget(0);
        }
        if (gamepad1.y && !yWasDown) {
            holdOn = !holdOn;
        }
        yWasDown = gamepad1.y;

        double heading = heading();
        double slow = gamepad1.left_bumper ? SLOW_MODE_SCALE : 1.0;

        // 1) Read the sticks. Pushing a stick up gives a NEGATIVE number, so flip it. Squaring
        //    gives finer control near the middle.
        double stickForward = FieldCentric.shape(-gamepad1.left_stick_y) * slow;
        double stickRight = FieldCentric.shape(gamepad1.left_stick_x) * slow;
        double stickTurn = FieldCentric.shape(gamepad1.right_stick_x) * slow;

        // 2) Turn: use the stick, or hold the heading when the stick is let go.
        double turn = holdOn ? hold.update(heading, stickTurn, dt) : stickTurn;

        // 3) Field-centric: turn "away from the driver" into the robot's own directions.
        double[] robotMove = FieldCentric.toRobot(stickForward, stickRight, heading);

        // 4) Mix into four wheel powers and drive.
        double[] power = FieldCentric.mix(robotMove[0], robotMove[1], turn);
        frontLeft.setPower(power[0]);
        frontRight.setPower(power[1]);
        backLeft.setPower(power[2]);
        backRight.setPower(power[3]);

        telemetry.addData("Heading hold", holdOn ? "ON" : "OFF");
        telemetry.addData("Heading", "%.1f deg   target %.1f deg", Math.toDegrees(heading), Math.toDegrees(hold.getTarget()));
        telemetry.addData("Move (robot)", "forward %.2f  right %.2f  turn %.2f", robotMove[0], robotMove[1], turn);
        telemetry.addData("Wheels FL FR BL BR", "%.2f %.2f %.2f %.2f", power[0], power[1], power[2], power[3]);
        telemetry.update();
    }

    @Override
    public void stop() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }

    // Heading in radians: goes UP when the robot turns LEFT.
    private double heading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }
}
