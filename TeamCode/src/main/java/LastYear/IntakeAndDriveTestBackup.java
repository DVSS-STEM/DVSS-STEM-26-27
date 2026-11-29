package LastYear;

//imports{

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

//}

@TeleOp

public class IntakeAndDriveTestBackup extends LinearOpMode {

    //Motor Variables{

    private DcMotorEx intakeMotor;
    private DcMotorEx stage2Motor;
    private DcMotorEx flywheelMotor;
    private DcMotorEx backRightMotor;
    private DcMotorEx backLeftMotor;
    private DcMotorEx frontRightMotor;
    private DcMotorEx frontLeftMotor;
    private Servo flwServo;


    //}

    public void runOpMode(){

        //Motor Setup{
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flyWheelMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        stage2Motor = hardwareMap.get(DcMotorEx.class, "stage2Motor");

        backRightMotor = hardwareMap.get(DcMotorEx.class, "backRightMotor");
        backLeftMotor = hardwareMap.get(DcMotorEx.class, "backLeftMotor");
        frontRightMotor = hardwareMap.get(DcMotorEx.class, "frontRightMotor");
        frontLeftMotor = hardwareMap.get(DcMotorEx.class, "frontLeftMotor");

        flwServo = hardwareMap.get(Servo.class, "flwServo");


        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);



        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        stage2Motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        //}

        //Starting Intake Velocities and WFS{
        double flyVel = 1000;
        int fly_dir = 0;
        int maxIntakeVel = 2700;
        int stgdir = -1;
        double stgVel = 0;
        double intVel = 0;
        boolean lock = true;
        boolean servoDown = true;
        double posDown = 0.5;
        double posUp = 2.5;
        double pos = posUp;
        waitForStart();

        //}

        while (opModeIsActive()) {

            //DRIVE CODE{

            double y = -gamepad1.left_stick_y; // Gamepad Y is naturally inverted; flip it here
            double x = gamepad1.left_stick_x * 1.1; // Counteract imperfect strafing
            double rx = gamepad1.right_stick_x;

            // Denominator scales powers down if the total exceeds 1.0
            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double maxVelocity = 2000;
            double frontLeftPower = ((y + x + rx)/ denominator)*maxVelocity;
            double backLeftPower = ((-y + x - rx) / denominator)*maxVelocity;
            double frontRightPower = ((y - x - rx) / denominator)*maxVelocity;
            double backRightPower = ((-y - x + rx) / denominator)*maxVelocity;

            frontLeftMotor.setVelocity(-frontLeftPower);
            backLeftMotor.setVelocity(backLeftPower);
            frontRightMotor.setVelocity(-frontRightPower);
            backRightMotor.setVelocity(backRightPower);
            //}


            //flywheel controls{

            if (gamepad1.bWasReleased()){
                if (fly_dir != 0){
                    fly_dir = 0;
                }
                else {
                    fly_dir = 1;
                }
            }

            if (gamepad1.yWasReleased()){
                fly_dir = -fly_dir;
            }




            if (gamepad1.dpad_up){
                flyVel+=4;
            }
            if (gamepad1.dpad_down){
                flyVel-=4;
            }
            flywheelMotor.setVelocity(((int) flyVel)*fly_dir);
            telemetry.addData("fly Velocity:", flywheelMotor.getVelocity()/28 * 60);
            telemetry.addData("fly Velocity after reduction:", (flywheelMotor.getVelocity()/28 * 60));
            telemetry.addData("fly Velocity set point:", ((int) flyVel)/28 *60);



            //}

            //INTAKE CONTROLS{

            stgVel = gamepad1.right_trigger;
            intVel = gamepad1.left_trigger;



            if (gamepad1.leftBumperWasReleased()){
                if (lock){
                    lock = false;
                }
                else {
                    lock = true;
                }
            }

            if (lock == true){
                stgVel = intVel;
            }


            if (gamepad1.rightBumperWasReleased()){
                stgdir = -stgdir;
            }




            stage2Motor.setVelocity((-stgVel)*stgdir*maxIntakeVel);
            telemetry.addData("stg Velocity:", stage2Motor.getVelocity()/28 * 60);
            telemetry.addData("stg Velocity after reduction:", (stage2Motor.getVelocity()/28 * 60)/4);
            telemetry.addData("stg Velocity set point:", ((int) stgVel)/28 *60);




            intakeMotor.setVelocity(intVel*stgdir*4000);
            telemetry.addData("int Velocity:", intakeMotor.getVelocity()/28 * 60);
            telemetry.addData("int Velocity after reduction:", (intakeMotor.getVelocity()/28 * 60)/4);
            telemetry.addData("int Velocity set point:", ((int) intVel)/28 *60);


            telemetry.update();
            //}

            //flower controls{


            if (gamepad1.aWasReleased()){
                if (servoDown){
                    servoDown = false;
                }
                else {
                    servoDown = true;
                }
            }
            if (servoDown){
                pos = posUp;
            }
            else {
                pos = posDown;
            }
            flwServo.setPosition(pos);
            telemetry.addData("servo pos",pos);
            //}
        }

    }
}