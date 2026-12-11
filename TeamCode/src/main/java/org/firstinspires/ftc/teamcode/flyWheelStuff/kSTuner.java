package org.firstinspires.ftc.teamcode.flyWheelStuff;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.gamepad1;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;

/*
    kSTuner class for the fine-tuning of our static friction power

    the kS value is controlled with a remote and the motor's power is set to that value
 */
@TeleOp
public class kSTuner extends OpMode {

    public static double kS = 0; // the big man himself, Static friction
    // a list of indent values to increment Static friction by
    double[] increments = {0.000001, 0.00001, 0.0001, 0.001, 0.01};
    // the index in the aforementioned increment list
    int increment = 0;
    //double hoodPosition = 20;
    // flywheel object
    flywheel flyWheel = new flywheel();
    @Override
    public void init() {
        // gotta init our flywheel
        flywheel.init(hardwareMap);
    }

    // loop of user changing value of ks, setting motor power, and then repeating until we find a perfect value for kS
    @Override
    public void loop() {
        // setting power
        flyWheel.setMotorPower(kS);

        telemetry.addData("kS:", kS); // kS
        telemetry.addData("flywheel RPM:", flyWheel.getRPM()); // speed in RPM and ticks/second (on next line)
        telemetry.addData("flywheel RPM (clicks/second):", flyWheel.getTicksPerSecond());
        telemetry.addData("current increment amount:", increments[increment]); // displaying current increment amount for user
        //telemetry.addData("hoodPosition:", flyWheel.getHoodAngle());

        telemetry.update();

        // up/down, increasing kS. NOTE: might need to reverse the flywheel to avoid working with negatives
        if(gamepad1.dpadUpWasReleased()) {
            kS += increments[increment];
        } else if(gamepad1.dpadDownWasReleased()) {
            kS -= increments[increment];
        }

        // left/right changes increment
        if(gamepad1.dpadRightWasReleased()) {
            increment = (increment + 1) % increments.length; // add to increment, modulo to set back to 0 if you go overboard
        } else if(gamepad1.dpadLeftWasPressed()) {
            increment = (increment - 0) % increments.length; // subtract from increment, modulo sets it back to 0 once an increment of -5 is reached, meaning it works if you try to decrease below zero too
        }

        // right stick will control hood angle
        //hoodPosition += gamepad1.right_stick_y;
        //flyWheel.setHoodAngle(hoodPosition);
    }
}


