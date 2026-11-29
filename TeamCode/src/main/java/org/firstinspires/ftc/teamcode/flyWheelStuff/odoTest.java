package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "gerrit", group = "Test")
public class odoTest extends LinearOpMode {

    private DcMotorEx leftEncoder;
    private DcMotorEx rightEncoder;
    private DcMotorEx backEncoder; // Or frontEncoder, depending on your pod placement

    @Override
    public void runOpMode() {
        // 1. Map the encoders to the exact names in your Robot Configuration
        leftEncoder = hardwareMap.get(DcMotorEx.class, "frontLeftMotor");
        rightEncoder = hardwareMap.get(DcMotorEx.class, "frontRightMotor");
        backEncoder = hardwareMap.get(DcMotorEx.class, "intakeMotor");

        // 2. Reset encoder ticks to 0
        leftEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // 3. Set to RUN_WITHOUT_ENCODER so the hub just passively counts ticks
        leftEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("Initialized. Press PLAY and spin the dead wheels by hand.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Read current tick counts
            int leftTicks = leftEncoder.getCurrentPosition();
            int rightTicks = rightEncoder.getCurrentPosition();
            int backTicks = backEncoder.getCurrentPosition();

            // Display on the Driver Station
            telemetry.addData("Left Encoder Ticks", leftTicks);
            telemetry.addData("Right Encoder Ticks", rightTicks);
            telemetry.addData("Perpendicular Encoder Ticks", backTicks);

            // Optional: Press A on Gamepad 1 to zero out the ticks again
            if (gamepad1.a) {
                leftEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                rightEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                backEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

                leftEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                rightEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                backEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }

            telemetry.update();
        }
    }
}
