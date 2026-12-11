package org.firstinspires.ftc.teamcode.flyWheelStuff;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/*
    kVTuner class for the fine-tuning of our feed-forward power, MUST FIND kS FIRST!!!!!!

    the kV value is controlled with a remote and the motor's power is set to that value + kS
 */
@TeleOp
public class kPTuner extends OpMode {

    public static double kS = 0.08740; // MUST MUST MUST MUST MUST SET THIS VALUE ONCE IT IS FOUND THROUGH TESTING
    public static double kV = 0.00022; // MUST MUST MUST MUST MUST SET THIS VALUE ONCE IT IS FOUND THROUGH TESTING
    public static double kP = 0.00499; // the big man himself, proportional tuning
    public double goalRPM = -2350; // FIGURE THIS OUT THROUGH TESTING TOO!!!!!!!
    // a list of indent values to increment kP by
    double[] increments = {0.000001, 0.00001, 0.0001, 0.001, 0.01,0.1,1,10};
    // the index in the aforementioned increment list
    int increment = 0;
    double hoodPosition = 20;
    // flywheel object
    flywheel flyWheel = new flywheel();
    @Override
    public void init() {
        // gotta init our flywheel
        flywheel.init(hardwareMap);
    }

    // loop of user changing value of kV, setting motor power, and then repeating until we find a perfect value for kV
    @Override
    public void
    loop() {
        // setting power according to our control system
        double feedForward = kV * goalRPM + kS; // calculating what is needed to get up to speed
        double error = goalRPM - (flyWheel.getRPM()); // how far off are we?
        double feedBack = kP * error; // multiplying that by proportional to get the power we need to supply to fix our error
        flyWheel.setMotorPower(feedForward + feedBack);

        telemetry.addData("kP:", kP); // kP
        telemetry.addData("target RPM:", goalRPM);
        telemetry.addData("error:", error);
        telemetry.addData("flywheel RPM:", flyWheel.getRPM()); // speed in RPM
        telemetry.addData("current increment amount:", increments[increment]); // displaying current increment amount for user
        telemetry.addData("motor power:" +
                "" +
                "",feedForward + feedBack);
        telemetry.update();

        // a sets to full speed, b sets to half speed
        if(gamepad1.a) {
            goalRPM = -2350; // CHANGE FULL SPEED LATER
        } else if(gamepad1.b) {
            goalRPM = -1100;
        }

        // up/down, increasing kV. NOTE: might need to reverse the flywheel to avoid working with negatives
        if(gamepad1.dpadUpWasReleased()) {
            kP += increments[increment];
        } else if(gamepad1.dpadDownWasReleased()) {
            kP -= increments[increment];
        }

        // left/right changes increment
        if(gamepad1.dpadRightWasReleased()) {
            increment = (increment + 1) % increments.length; // add to increment, modulo to set back to 0 if you go overboard
        } else if(gamepad1.dpadLeftWasReleased()) {
            increment = (increment - 0) % increments.length; // subtract from increment, modulo sets it back to 0 once an increment of -5 is reached, meaning it works if you try to decrease below zero too
        }

        // right stick will control hood angle
        // hoodPosition += gamepad1.right_stick_y;
        //flyWheel.setHoodAngle(hoodPosition);
    }
}


