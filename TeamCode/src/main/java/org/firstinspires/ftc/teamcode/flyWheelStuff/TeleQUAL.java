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
public class TeleQUAL extends LinearOpMode {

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
        aprilTagProcessor.setDecimation(1);
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                //.setCameraResolution(new android.util.Size(800, 600)) // Sharper image than default 640x480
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

        // Flower Ramp States: 0 = Down, 1 = Up, 2 = Middle
        int flowerState = 0;

        // Auto-Lock State
        boolean autoLockMode = false;

        waitForStart();
        //}

        while (opModeIsActive()) {

            AprilTagClusterDetection target = getTargetHive(isRedAlliance);

            double bearing = Double.NaN;
            double targetRPM = Double.NaN;

            if (target != null && target.ftcPose != null) {
                bearing = target.ftcPose.bearing;
                double camX = target.ftcPose.x;
                double camY = target.ftcPose.y;

                // Use camX and camY for your flywheel calculation
                targetRPM = calculateFlywheelRPM(camX, camY);
            }

            // Toggle Alliance Color with D-Pad Left
            if (gamepad1.dpadLeftWasReleased()) {
                isRedAlliance = !isRedAlliance;
            }

            // Toggle Auto-Lock Mode & Set Ramp to Middle on Left Bumper
            if (gamepad1.leftBumperWasReleased()) {
                autoLockMode = !autoLockMode;
                flowerState = 2; // Moves to middle and stays there even when toggled off
            }

            // Toggle Up/Down on A (Also exits Middle state back to Down)
            if (gamepad1.aWasReleased()) {
                if (flowerState == 0) {
                    flowerState = 1; // Move Up
                } else {
                    flowerState = 0; // Move Down (from Up OR Middle)
                }
            }

            //DRIVE CODE + AUTO-YAW{
            double forward = -gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x;
            double turn = -gamepad1.right_stick_x;

            boolean isLocked = false;

            // Auto-Lock Mode: Stops translation and auto-adjusts heading when target is detected
            if (autoLockMode && !Double.isNaN(bearing) && !(targetRPM == 2350)) {
                forward = 0;
                lateral = 0;
                double kP = 0.025; // Tune this if it oscillates or turns too slowly
                turn = Math.max(-1.0, Math.min(1.0, bearing * kP));
                isLocked = true;
                /*

                -------------------------------ADD HOLD CODE---------------------------------------

                 */

            }
            // Manual Hold Right Stick Button (R3) fallback
            else if (gamepad1.right_stick_button && !Double.isNaN(bearing)) {
                double kP = 0.025;
                turn = Math.max(-1.0, Math.min(1.0, bearing * kP));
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

            // Auto-adjust flywheel setpoint to camera-calculated RPM while locked onto target
            double activeFlyVel = (isLocked && !Double.isNaN(targetRPM)) ? targetRPM : flyVel;

            if (fly_dir == 1 || fly_dir == -1) {
                flyWheel.setTunedFlyVelocity(((int) activeFlyVel) * fly_dir);
            } else flyWheel.setMotorPower(0);
            telemetry.addData("fly Velocity:", flyWheel.getRPM());
            telemetry.addData("fly Velocity after reduction:", (flyWheel.getRPM()));
            telemetry.addData("fly Velocity set point:", ((int) activeFlyVel));
            //}

            //INTAKE CONTROLS{
            stgVel = gamepad1.right_trigger;
            intVel = gamepad1.left_trigger;

            if (gamepad1.rightBumperWasReleased()) {
                stgdir = -stgdir;
            }

            stage2Motor.setVelocity((-stgVel) * stgdir * maxIntakeVel);
            if (stgdir == 1) {
                telemetry.addData("Intake backwards"," ♥♥♥♥♥♥♥♥♥♥♥♥♥");
            }
            telemetry.addData("stg Velocity:", stage2Motor.getVelocity() / 28 * 60);
            telemetry.addData("stg Velocity after reduction:", (stage2Motor.getVelocity() / 28 * 60) / 4);
            telemetry.addData("stg Velocity set point:", ((int) stgVel) / 28 * 60);

            intakeMotor.setVelocity(intVel * stgdir * 4000);
            telemetry.addData("int Velocity:", intakeMotor.getVelocity() / 28 * 60);
            telemetry.addData("int Velocity after reduction:", (intakeMotor.getVelocity() / 28 * 60) / 4);
            telemetry.addData("int Velocity set point:", ((int) intVel) / 28 * 60);
            //}

            //flower controls{
            if (flowerState == 0) { // Down
                rightFlwServo.setPosition(1);
                leftFlwServo.setPosition(0);
            } else if (flowerState == 1) { // Up (Fixed inverted values)
                rightFlwServo.setPosition(0);
                leftFlwServo.setPosition(1);
            } else if (flowerState == 2) { // Middle
                rightFlwServo.setPosition(0.90);
                leftFlwServo.setPosition(0.1);
            }
            telemetry.addData("Flower State", flowerState == 0 ? "DOWN" : (flowerState == 1 ? "UP" : "MIDDLE"));
            //}

            // Intake Servo Toggle
            if (gamepad1.xWasReleased()) {
                serpow = (serpow == 1) ? 0 : 1;
            }
            rightIntServo.setPower(serpow);
            leftIntServo.setPower(-serpow);

            // Vision & Lock Telemetry
            telemetry.addData("Auto-Lock Armed", autoLockMode);
            telemetry.addData("Lock Status", isLocked ? "☺☺☺☺☺☺☺☺☺☺☺☺" : (autoLockMode ? "SEARCHING..." : "OFF"));
            telemetry.addData("Target Alliance", isRedAlliance ? "RED (D-Pad Left to switch)" : "BLUE (D-Pad Left to switch)");
            telemetry.addData("Hive Bearing", bearing);
            telemetry.addData("Target RPM (Cam)", targetRPM);
            telemetry.update();
        }

        // Clean up camera when OpMode stops
        visionPortal.close();
    }

    private double calculateFlywheelRPM(double camX, double camY) {
        // 1. Distance in inches (adjust shooterOffset if shooter is behind camera)
        double shooterOffset = 7;
        double d = Math.hypot(camX, camY) + shooterOffset;

        // 2. Robot & Field Constants (in inches)
        double g = 386.1;               // Gravity in in/s^2
        double theta = Math.toRadians(27.0);
        double targetHeight = 57;     // REPLACE with target height in inches
        double shooterHeight = 12.5;    // REPLACE with shooter exit height in inches
        double deltaH = targetHeight - shooterHeight;

        // 3. Exit velocity (in/s)
        double denom = 2.0 * Math.pow(Math.cos(theta), 2) * (d * Math.tan(theta) - deltaH);
        if (denom <= 0){
            telemetry.addData("DOOOOONT","SHOOOOOOOOOOOOOOOOOT");
            return 2350; // Fallback if target is too close/steep for 27 deg
        }
        double v0 = Math.sqrt((g * d * d) / denom);

        // 4. Convert to RPM
        double wheelDiameter = 4;     // REPLACE with your flywheel diameter in inches
        double slipFactor = 1.4;       // Tune this (~0.5 for single wheel, ~0.9 for dual wheel)
        double rpm = (v0 / (Math.PI * wheelDiameter * slipFactor)) * 60.0;

        return rpm;
    }

    private AprilTagClusterDetection getTargetHive(boolean targetRed) {
        String prefix = targetRed ? "R" : "B";
        for (AprilTagDetection detection : aprilTagProcessor.getDetections()) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                if (cluster.metadata != null &&
                        cluster.ftcPose != null &&
                        cluster.metadata.name.startsWith(prefix) &&
                        Math.abs(cluster.ftcPose.roll) < 90.0) {
                    return cluster;
                }
            }
        }
        return null;
    }
}