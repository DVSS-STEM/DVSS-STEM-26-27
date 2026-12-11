package org.firstinspires.ftc.teamcode.flyWheelStuff;


//imports{
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;

// Vision Imports
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
//}

@TeleOp
public class divingcam extends LinearOpMode {

    //Motor Variables{
    private DcMotorEx intakeMotor;
    private DcMotorEx stage2Motor;
    private Servo leftFlwServo;
    private Servo rightFlwServo;

    private CRServo leftIntServo;
    private CRServo rightIntServo;
    //}

    private Follower follower;

    // Vision Variables
    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;
    private boolean isRedAlliance = true; // Default to Red; toggle with D-Pad Left

    public void runOpMode(){
        follower = Constants.create(hardwareMap);

        // Initialize AprilTag Vision (Change "Webcam 1" to your configured camera name)
        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTagProcessor)
                .build();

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
        boolean servoMiddle = true;
        double posDown = 1;
        double posUp = 0;
        double pos = posUp;
        waitForStart();
        //}

        while (opModeIsActive()) {

            // Toggle Alliance Color with D-Pad Left
            if (gamepad1.dpadLeftWasReleased()) {
                isRedAlliance = !isRedAlliance;
            }

            //DRIVE CODE + AUTO-YAW{
            double forward = -gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x;
            double turn = -gamepad1.right_stick_x;

            // Hold Right Stick Button (R3) to auto-aim at your alliance's Hive cell
            if (gamepad1.right_stick_button) {
                double bearing = getHiveBearing(isRedAlliance);
                if (!Double.isNaN(bearing)) {
                    double kP = 0.025; // Tune this if it oscillates or turns too slowly
                    turn = bearing * kP;
                }
            }

            follower.manual(forward, lateral, turn);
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
            //}
            if (gamepad1.aWasReleased()) {
                if (servoDown) {
                    servoDown = false;
                } else {
                    servoDown = true;
                }
            }

            if (gamepad1.leftBumperWasReleased()){




            }

            //flower controls{
            if (servoDown) {
                rightFlwServo.setPosition(1);
                leftFlwServo.setPosition(0);
            } else {
                rightFlwServo.setPosition(1);
                leftFlwServo.setPosition(0);
            }
            telemetry.addData("servo pos", pos);
            //}

            // Intake Servo Toggle (fixed bug where two 'if' statements canceled each other out)
            if (gamepad1.xWasReleased()) {
                serpow = (serpow == 1) ? 0 : 1;
            }
            rightIntServo.setPower(serpow);
            leftIntServo.setPower(-serpow);

            // Vision Telemetry
            telemetry.addData("Target Alliance", isRedAlliance ? "RED (D-Pad Left to switch)" : "BLUE (D-Pad Left to switch)");
            telemetry.addData("Hive Bearing", getHiveBearing(isRedAlliance));
            telemetry.update();
        }

        // Clean up camera when OpMode stops
        visionPortal.close();
    }

    // Helper method to find your alliance's scorable Hive cell and return its bearing
    private double getHiveBearing(boolean targetRed) {
        String prefix = targetRed ? "R" : "B";
        for (AprilTagDetection detection : aprilTagProcessor.getDetections()) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                // Check alliance color AND confirm cell is upright (roll < 90 deg)
                if (cluster.metadata != null &&
                        cluster.metadata.name.startsWith(prefix) &&
                        Math.abs(cluster.ftcPose.roll) < 90.0) {
                    return cluster.ftcPose.bearing;
                }
            }
        }
        return Double.NaN; // No valid cluster in view
    }
}
