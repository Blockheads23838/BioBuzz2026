package org.firstinspires.ftc.teamcode.blockheads.robot2;

/*
 * FieldCentric: the two bits of math a mecanum robot needs for field-centric driving.
 * Plain Java with no FTC imports, so it can be tested on a laptop.
 *
 * 1) toRobot(): the driver pushes the stick toward a place on the FIELD ("away from me").
 *    The robot may be facing any way, so we turn that push into "forward" and "right" for
 *    the ROBOT.
 * 2) mix(): turns "forward, right, turn" into the four wheel powers.
 *
 * Directions used everywhere in this file:
 *   - forward: + = away from the driver (field) or toward the robot's front (robot)
 *   - right:   + = to the right
 *   - turn:    + = turn RIGHT (clockwise)
 *   - heading: + = the robot has turned LEFT (counter-clockwise) from "forward". This is what the
 *              FTC IMU gives.
 */
public class FieldCentric {

    // Turn a field-direction push into a robot-direction push.
    // Example: the robot has turned 90 degrees LEFT. The driver pushes the stick UP (field
    // forward). For the robot that direction is now to its RIGHT, so the answer is
    // forwardRobot = 0, rightRobot = 1.
    // Returns {forwardRobot, rightRobot}.
    public static double[] toRobot(double forwardField, double rightField, double headingRad) {
        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);
        double forwardRobot = forwardField * cos - rightField * sin;
        double rightRobot = forwardField * sin + rightField * cos;
        return new double[]{forwardRobot, rightRobot};
    }

    // Mecanum mixing. Returns the four wheel powers {frontLeft, frontRight, backLeft, backRight}.
    // Each wheel gets a different mix of the three requests. If any power would go over 1.0,
    // all four are shrunk by the same amount so the robot still moves in the direction asked.
    public static double[] mix(double forward, double right, double turn) {
        double frontLeft = forward + right + turn;
        double frontRight = forward - right - turn;
        double backLeft = forward - right + turn;
        double backRight = forward + right - turn;

        double biggest = Math.max(1.0, Math.max(Math.max(Math.abs(frontLeft), Math.abs(frontRight)),
                Math.max(Math.abs(backLeft), Math.abs(backRight))));
        return new double[]{frontLeft / biggest, frontRight / biggest, backLeft / biggest, backRight / biggest};
    }

    // Squares a stick value but keeps its sign: small pushes become even smaller (fine control
    // for lining up), and a full push is still 1.0.
    public static double shape(double stick) {
        return stick * Math.abs(stick);
    }
}
