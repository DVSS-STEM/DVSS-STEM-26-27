package LastYear;

//imports
//eventloop components

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.*;
import java.util.List;

@TeleOp(name="IsHackerBlue")
public class isHackerBlue extends LinearOpMode {
    // Motor and servo declarations
    private DcMotorEx frontLeftMotor;
    private DcMotorEx backLeftMotor;
    private DcMotorEx frontRightMotor;
    private DcMotorEx backRightMotor;
    // here marks the beginning of the new additions and their resulting errors. NOTE: you have to add these into both the brain's I/O and the initializeHardware method
    private DcMotor intakeMotor;
    private DcMotorEx flyWheelMotor;

    private Servo cameraServo;
    private Servo hoodServo; // in case it isn't obvious this controls the "hood" that directs the balls out of the flywheels
    double hoodPos = 0; // tracks the hoods position
    private Servo rollServo; // controls the rolling of the balls into the flywheel
    //adjusting flywheel intake
    //private boolean fly_on = false;
    private double fly_dir = 0.00;
    private double fly_pow = 1.00;
    private static boolean last_up = false;
    private static boolean last_down = false;
    boolean lastFlyToggle = false;
    boolean lastFlyReverse = false;
    boolean engaged = true;
    boolean lastRollToggle = false;
    double xc = 0;
    double yc = 0;
    double zc = 0;
    double angle = 0;
    double pitch = 0;
    static final double ROBOT_RADIUS_M = 228.6;


    /*
    double a = 10.0;
    double b = 10.0;
    double c = 0.05; // 0.05
    double d = 0.000357143;*/

    VisionPortal visionPortal;
    AprilTagProcessor aprilTag;
    int TARGET_TAG_ID = 20;

    @Override
    public void runOpMode() {
        // Initialize hardware
        initializeHardware();
        //flyWheelMotor.setVelocityPIDFCoefficients(a,b,c,d);
        rollServo.setPosition(0);
        hoodServo.setPosition(41.483 * Math.PI / 180);
        flyWheelMotor.setVelocityPIDFCoefficients(100, 0, 0, 15.2);
        fly_pow = 1300;
        fly_dir = 0;
        cameraServo.setPosition(10 * Math.PI / 180);
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagOutline(true)
                .setOutputUnits(DistanceUnit.METER, AngleUnit.DEGREES)
                .build();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .build();

        waitForStart();

        while (opModeIsActive()) { //NOTE: I HAVE SWAPPED THE STICK X's FOR A QUICK FIX TO A PROBLEM. FIX IT AND THEN SWITCH THEM BACK!!!
            double y = -gamepad1.left_stick_y; // left stick x and y - strafe
            double x = -gamepad1.right_stick_x;
            double rx = gamepad1.left_stick_x; // right stick x - rotate
            double ry = -gamepad1.right_stick_y*0.5; // right stick y - hood
            boolean leftTrigger = gamepad1.left_trigger > 0 || gamepad1.left_trigger < 0; // left trigger - intake
            boolean leftBumper = gamepad1.left_bumper;
            boolean rightTrigger =  gamepad1.right_trigger > 0 || gamepad1.right_trigger < 0;
            double frontLeftPower = 0; // we set the power to zero so it doesn't keep going the direction the rest of the way
            double backLeftPower = 0;
            double frontRightPower = 0;
            double backRightPower = 0;
            double intakePower = 0;
            double flywheelPower = 0;

            // APRILTAG TARGETING
            Double yaw = getTagYaw(TARGET_TAG_ID);
            if (yaw != null) {
                telemetry.addLine("TARGET TAG FOUND");

                telemetry.addData("Yaw needed (deg)", "%.1f", yaw);
                if ((rightTrigger||(gamepad2.right_trigger>0))){
                    Movement(0, 0, yaw, 10000);
                    engaged = false;
                    rollServo.setPosition(Math.PI);
                    WaitForDrive();
                }

            }
            else {
                telemetry.addLine("Target tag not visible or pose unavailable");

            }

            // SETTING MOTOR POWERS FOR DRIVETRAIN
            double scaler = Math.max(Math.abs(x) + Math.abs(y) + Math.abs(rx), 1); // stores whichever's largest, the largest wheel power (one wheel will for sure get all negative or all positive values for every one), or 1, since all wheel power is capped at 1
            frontLeftPower = (y + x + rx) / scaler;
            frontRightPower = (y - x - rx) / scaler;
            backLeftPower = (y - x + rx) / scaler;
            backRightPower = (y + x - rx) / scaler;

            // altering the hood rotation
            //if(ry * ry > 0) {
            //    hoodPos += ry * Math.PI / 180 / 8;
            //} else {
            //    hoodPos = hoodServo.getPosition();
            //}

            if(gamepad1.dpad_right || gamepad2.left_stick_x > 0) {
                hoodPos += 0.5* Math.PI / 180 / 8;
            } else if (gamepad1.dpad_left || gamepad2.left_stick_x < 0) {
                hoodPos -= 0.5 * Math.PI / 180 / 8;
            } else {
                hoodPos = hoodServo.getPosition();
            }

            if(hoodPos > Math.PI / 3.7){
                hoodPos = Math.PI / 3.7;
            }
            if(hoodPos < Math.PI / 6) {
                hoodPos = Math.PI / 6;
            }
            hoodServo.setPosition(hoodPos);

            // flywheel

            //if(rightTrigger > 0) {
            //    flywheelPower = rightTrigger;
            //    rollServo.setPosition(90);
            //    startTime = System.currentTimeMillis();
            //}


            if (gamepad1.a && (fly_dir == 0) && !lastFlyToggle){
                fly_dir = 1;
            } else if (gamepad1.a && (fly_dir != 0) && !lastFlyToggle){
                fly_dir = 0;
            }

            /*
            if (gamepad1.b && !fly_on && fly_dir>0 && !lastFlyReverse){
                fly_dir = -1.0;
            } else if (gamepad1.b && !fly_on && fly_dir<0 && !lastFlyReverse){
                fly_dir = 1.0;
            } */

            if ((gamepad1.dpad_up || -gamepad2.left_stick_y > 0) && !last_up && (flyWheelMotor.getPower() < 1)){
                fly_pow += 70;

            } else if ((gamepad1.dpad_down || -gamepad2.left_stick_y < 0) && !last_down){
                fly_pow -= 10;
            }
            // ------------------------------------------------------------------------------

            if (fly_pow<0){
                fly_pow = 0;
            }
            if (fly_pow>5000){
                fly_pow = 5000;
            }

            if((gamepad1.right_bumper || gamepad2.right_bumper) && !lastRollToggle) {
                if(engaged) {
                    engaged = false;
                    rollServo.setPosition(Math.PI);
                } else {
                    engaged = true;
                    rollServo.setPosition(0);
                }
            }

            // intaking
            if(leftTrigger && !leftBumper){ // may not need the extra checks in conditional but I'm tryna code fast so if it stops it from erroring so be it
                intakePower = gamepad1.left_trigger;
            }

            if(leftBumper && !leftTrigger) {
                intakePower = -0.8;
            }
            // 1
            if(gamepad2.left_trigger != 0 || gamepad2.y) {
                hoodServo.setPosition(30 * Math.PI / 180);
                flyWheelMotor.setVelocityPIDFCoefficients(436, 0, 0, 19);
                fly_pow = 1110;
                fly_dir = 1;
            }
            // 2
            if(gamepad2.b) {
                hoodServo.setPosition(40.24 * Math.PI / 180);
                flyWheelMotor.setVelocityPIDFCoefficients(100, 0, 0, 15.2);
                fly_pow = 1175;
                fly_dir = 1;
            }
            // 3
            if(gamepad2.a) {
                hoodServo.setPosition(42.33 * Math.PI / 180);
                flyWheelMotor.setVelocityPIDFCoefficients(100, 0, 0, 15.2);
                fly_pow = 1175;
                fly_dir = 1;
            }
            // 4
            if(gamepad2.x) {
                hoodServo.setPosition(41.483 * Math.PI / 180);
                flyWheelMotor.setVelocityPIDFCoefficients(100, 0, 0, 15.2);
                fly_pow = 1300;
                fly_dir = 1;
            }
            // 5
            if(gamepad2.dpad_up || gamepad2.left_bumper) {
                hoodServo.setPosition(41.483 * Math.PI / 180);//changed from 47.42
                flyWheelMotor.setVelocityPIDFCoefficients(100, 0, 0, 15);
                fly_pow = 1440;
                fly_dir = 1;
            }
            // 6
            if(gamepad2.dpad_left) {
                hoodServo.setPosition(45.773 * Math.PI / 180);
                flyWheelMotor.setVelocityPIDFCoefficients(1400, 0, 0, 600);
                fly_pow = 1640;
                fly_dir = 1;
            }
            // 7
            if(gamepad2.dpad_down) {
                hoodServo.setPosition(46.2504 * Math.PI / 180);
                flyWheelMotor.setVelocityPIDFCoefficients(120, 0, 0, 14.3);
                fly_pow = 1760;
                fly_dir = 1;
            }
            /*
            if(gamepad2.dpad_down) {
                hoodServo.setPosition(36 * Math.PI / 180);
                fly_pow = 0.9;
            }
            if(gamepad2.dpad_right) {
                hoodServo.setPosition(39 * Math.PI / 180);
                fly_pow = 0.9;
            } */
            /*
            if (fly_on){
                flywheelPower = 1.00*fly_dir*fly_pow;
            } else{
                flywheelPower = 0.00;
            }
            */
            flywheelPower = 1.00*fly_dir*fly_pow;


            last_down = gamepad1.dpad_down || -gamepad2.left_stick_y < 0;
            last_up = gamepad1.dpad_up || -gamepad2.left_stick_y > 0;
            lastFlyToggle = gamepad1.a;
            lastFlyReverse = gamepad1.b;
            lastRollToggle = gamepad1.right_bumper;

            frontLeftMotor.setPower(frontLeftPower);
            backLeftMotor.setPower(backLeftPower);
            frontRightMotor.setPower(frontRightPower);
            backRightMotor.setPower(backRightPower);
            intakeMotor.setPower(intakePower);
            flyWheelMotor.setVelocity(flywheelPower); // notice different statement used. Sets motor to specific ticks/s. to convert rpm to ticks/s divide by 60.
            telemetry.addData("Power:", flyWheelMotor.getPower());
            telemetry.addData("RPM:", flyWheelMotor.getVelocity());
            telemetry.addData("Angle:", hoodPos * 180 / Math.PI);

            telemetry.addData("FL:", frontLeftMotor.getVelocity());
            telemetry.addData("BL:", backLeftMotor.getVelocity());
            telemetry.addData("FR:", frontRightMotor.getVelocity());
            telemetry.addData("BR:", backRightMotor.getVelocity());
            telemetry.addData("x: ",xc);
            telemetry.addData("y: ",yc);
            telemetry.addData("z: ",zc);
            telemetry.addData("rotation: ",angle);
            telemetry.addData("pitch: ", pitch);

            if(engaged) {
                telemetry.addLine("Blocker Engaged");
            } else {
                telemetry.addLine("Blocker Disengaged");
            }
            telemetry.update();
        }
    }

    /** * Returns the yaw angle (degrees) of the specified AprilTag ID. * Returns null if the tag is not found or pose is unavailable. */
    private Double getTagYaw(int tagId) {
        List<AprilTagDetection> detections = aprilTag.getDetections();
        for (AprilTagDetection detection : detections) {
            if (detection.id == tagId && detection.ftcPose != null) {
                angle = detection.ftcPose.yaw;
                yc = detection.ftcPose.y + 0.1537 * Math.sin(angle * Math.PI / 180) + 0.1537 * Math.cos(53.673 * Math.PI / 180 - angle * Math.PI / 180);
                xc = detection.ftcPose.x - 0.1537 * Math.sin(53.673 * Math.PI / 180 - angle * Math.PI / 180) - 0.1537 * Math.cos(angle * Math.PI / 180);
                zc = detection.ftcPose.z;
                pitch = detection.ftcPose.pitch;

                double x = 0;

                x = Math.atan(xc/yc)*(180/Math.PI);

                return x;

                /*
                yc = detection.ftcPose.y + 0.159 - 0.075;
                xc = detection.ftcPose.x - 0.159*((yc*yc)/4);
                zc = detection.ftcPose.z;
                angle = detection.ftcPose.yaw;
                pitch = detection.ftcPose.pitch;

                double x = 0;

                x = Math.atan(xc/yc)*(180/Math.PI);

                return x;*/
            }

        }
        return null;
    }

    // NOTE NOTE NOTE: TS IS NOT THE SAME AS IN THE AUTOS. IDK WHY WE EVER USED POWER, BUT WE USE VELOCITY NOW
    public void Movement(double x, double y, double rx, double power) {
        rx = rx*(Math.PI/180);
        //turns mm to ticks
        int targetTicksX = (int)((x/(0.1*Math.PI))*420);
        int targetTicksY = (int)((y/(0.1*Math.PI))*420);

        frontLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        //turns ticks into position
        int frontLeft = frontLeftMotor.getCurrentPosition()+targetTicksX-targetTicksY-((int)(2*rx*ROBOT_RADIUS_M));
        int frontRight = frontLeftMotor.getCurrentPosition()+targetTicksX+targetTicksY+((int)(2*rx*ROBOT_RADIUS_M));
        int backLeft = frontLeftMotor.getCurrentPosition()+targetTicksX-targetTicksY+((int)(2*rx*ROBOT_RADIUS_M));
        int backRight = frontLeftMotor.getCurrentPosition()+targetTicksX+targetTicksY-((int)(2*rx*ROBOT_RADIUS_M));

        //sets target posiotion
        frontLeftMotor.setTargetPosition(frontLeft);
        frontRightMotor.setTargetPosition(frontRight);
        backLeftMotor.setTargetPosition(backLeft);
        backRightMotor.setTargetPosition(backRight);

        //switch to run to position mode
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        backRightMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        //set power
        frontLeftMotor.setVelocity(power);
        frontRightMotor.setVelocity(power);
        backLeftMotor.setVelocity(power);
        backRightMotor.setVelocity(power);
    }

    public void WaitForDrive(){
        while (opModeIsActive() & (frontLeftMotor.isBusy()||frontRightMotor.isBusy()||backLeftMotor.isBusy()||backRightMotor.isBusy())){
            idle();
        }
        frontLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontLeftMotor.setPower(0);
        frontRightMotor.setPower(0);
        backLeftMotor.setPower(0);
        backRightMotor.setPower(0);
    }

    private void initializeHardware() {
        // Motor initialization
        /*
        frontLeftMotor = hardwareMap.dcMotor.get("backRightMotor");
        backLeftMotor = hardwareMap.dcMotor.get("frontRightMotor");
        frontRightMotor = hardwareMap.dcMotor.get("backLeftMotor");
        backRightMotor = hardwareMap.dcMotor.get("frontLeftMotor");
        */
        frontLeftMotor = hardwareMap.get(DcMotorEx.class, "backRightMotor");
        backLeftMotor = hardwareMap.get(DcMotorEx.class, "frontRightMotor");
        frontRightMotor = hardwareMap.get(DcMotorEx.class, "backLeftMotor");
        backRightMotor = hardwareMap.get(DcMotorEx.class, "frontLeftMotor");
        intakeMotor = hardwareMap.dcMotor.get("intakeMotor");
        flyWheelMotor = hardwareMap.get(DcMotorEx.class, "flyWheelMotor");
        hoodServo = hardwareMap.servo.get("hoodServo");
        rollServo = hardwareMap.servo.get("rollServo");
        cameraServo = hardwareMap.servo.get("cameraServo");

        // Set motor directions
        backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        flyWheelMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        // set flywheel to use encoder so we can use ticks for more reliable shooting
        flyWheelMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); // this one resets the motor encoder as is best practice
        flyWheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Ensure all motors have BRAKE behavior set
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flyWheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }
}
