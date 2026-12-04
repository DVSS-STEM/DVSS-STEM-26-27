package org.firstinspires.ftc.teamcode.flyWheelStuff;

//imports{
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;

import org.firstinspires.ftc.teamcode.pedro.Constants;
//}

@TeleOp

public class IntakeAndDriveTest extends LinearOpMode {

    //Motor Variables{

    private DcMotorEx intakeMotor;
    private DcMotorEx stage2Motor;
    private Servo leftFlwServo;
    private Servo rightFlwServo;

    private CRServo leftIntServo;
    private CRServo rightIntServo;


    //}

    private Follower follower;


    public void runOpMode(){
        follower = Constants.create(hardwareMap);
        //Motor Setup{
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        stage2Motor = hardwareMap.get(DcMotorEx.class, "stage2Motor");

        leftFlwServo = hardwareMap.get(Servo.class, "leftFlwServo");
        rightFlwServo = hardwareMap.get(Servo.class, "rightFlwServo");

        leftIntServo = hardwareMap.get(CRServo.class, "leftIntServo");
        rightIntServo = hardwareMap.get(CRServo.class, "rightIntServo");


        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        stage2Motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flywheel flyWheel = new flywheel();
        flywheel.init(hardwareMap);






        //}

        //Starting Intake Velocities and WFS{
        int serpow = 1;
        double flyVel = 2350;
        int fly_dir = 0;
        int maxIntakeVel = 2700;
        int stgdir = -1;
        double stgVel = 0;
        double intVel = 0;
        boolean lock = true;
        boolean servoDown = true;
        double posDown =  1;
        double posUp = 0;
        double pos = posUp;
        waitForStart();

        //}

        while (opModeIsActive()) {

            //DRIVE CODE{

            follower.manual(
                        -gamepad1.left_stick_y,
                        -gamepad1.left_stick_x,
                        -gamepad1.right_stick_x
                );
            follower.update();

            //}


            //flywheel controls{

            if (gamepad1.bWasReleased()) {
                if (fly_dir != 0) {
                    fly_dir = 0;
                } else {
                    fly_dir = 1;
                }
            }

            if (gamepad1.yWasReleased()) {
                fly_dir = -fly_dir;
            }


            if (gamepad1.dpad_up) {
                flyVel += 4;
            }
            if (gamepad1.dpad_down) {
                flyVel -= 4;
            }
            if (fly_dir == 1 || fly_dir == -1) {
                flyWheel.setTunedFlyVelocity(((int) flyVel) * fly_dir);
            } else flyWheel.setMotorPower(0);
            telemetry.addData("fly Velocity:", flyWheel.getRPM());
            telemetry.addData("fly Velocity after reduction:", (flyWheel.getRPM()));
            telemetry.addData("fly Velocity set point:", ((int) flyVel));


            //}

            //INTAKE CONTROLS{

            stgVel = gamepad1.right_trigger;
            intVel = gamepad1.left_trigger;


            if (gamepad1.leftBumperWasReleased()) {
                if (lock) {
                    lock = false;
                } else {
                    lock = true;
                }
            }

            if (lock == true) {
                stgVel = intVel;
            }


            if (gamepad1.rightBumperWasReleased()) {
                stgdir = -stgdir;
            }


            stage2Motor.setVelocity((-stgVel) * stgdir * maxIntakeVel);
            telemetry.addData("stg Velocity:", stage2Motor.getVelocity() / 28 * 60);
            telemetry.addData("stg Velocity after reduction:", (stage2Motor.getVelocity() / 28 * 60) / 4);
            telemetry.addData("stg Velocity set point:", ((int) stgVel) / 28 * 60);


            intakeMotor.setVelocity(intVel * stgdir * 4000);
            telemetry.addData("int Velocity:", intakeMotor.getVelocity() / 28 * 60);
            telemetry.addData("int Velocity after reduction:", (intakeMotor.getVelocity() / 28 * 60) / 4);
            telemetry.addData("int Velocity set point:", ((int) intVel) / 28 * 60);


            telemetry.update();
            //}

            //flower controls{


            if (gamepad1.aWasReleased()) {
                if (servoDown) {
                    servoDown = false;
                } else {
                    servoDown = true;
                }
            }
            if (servoDown) {
                rightFlwServo.setPosition(1);
                leftFlwServo.setPosition(0);
            } else {
                rightFlwServo.setPosition(1);
                leftFlwServo.setPosition(0);
            }

            telemetry.addData("servo pos", pos);
            //}

            //{

            if (gamepad1.xWasReleased()) {
                if (serpow == 1){
                    serpow = 0;
                }
                if (serpow == 0){
                    serpow = 1;
                }
            }
            rightIntServo.setPower(serpow);
            leftIntServo.setPower(-serpow);
            //}
        }

    }
}