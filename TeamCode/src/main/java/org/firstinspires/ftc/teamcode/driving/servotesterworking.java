package org.firstinspires.ftc.teamcode.driving;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

// A CLASS TO TEST THE RANGE OF MOTION AND THE WAY WE CONTROL OUR SERVOS
@Utility
public class servotesterworking extends LinearOpMode {


    double pos = 0; // sets starting position to 0
    Servo testServo; // prepares servo for init step
    Servo testServo2;

    @Override
    public void runOpMode() {
        init(hardwareMap);
        waitForStart();


        while(opModeIsActive()) {

            double pos1 = (gamepad1.left_stick_y); // adds right stick y to the rotation
            testServo2.setPosition(pos1);

            //sleep(100);

            double pos = (gamepad1.right_stick_y);

            testServo.setPosition(pos);// adds right stick y to the rotation
            /*

            sleep(100);
            testServo.setPosition(0);
            sleep(100);

            // sets the servo position to that amount to see if it's radians or as a percentage of the servo's range
            telemetry.addData("targetPosition:", pos);
            telemetry.addData("positionRead:", testServo.getPosition());
            telemetry.update();


            */
        }
    }

    private void init(HardwareMap hwMap){
        testServo = hwMap.get(Servo.class, "leftFlwServo");
        testServo2 = hwMap.get(Servo.class, "rightFlwServo");
    }
}