package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import org.firstinspires.ftc.teamcode.flyWheelStuff.flywheel;


import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.flyWheelStuff.flywheel;

@Autonomous(name = "UNDER_HIVE_2_BALL", group = "Autonomous")
public class UNDER_HIVE_2_BALL extends LinearOpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Hardware Variables
    private DcMotorEx intakeMotor;
    private DcMotorEx stage2Motor;
    private Servo leftFlwServo;
    private Servo rightFlwServo;
    private CRServo leftIntServo;
    private CRServo rightIntServo;
    private flywheel flyWheel;

    // Constants from TeleOp
    private final double POS_DOWN = 1.0;
    private final double POS_UP = 0.0;
    private final int MAX_STAGE1_VEL = 4000;
    private final int MAX_STAGE2_VEL = 2700;
    private final int TARGET_FLY_VEL = 2350;

    private boolean flywheelOn = false;

    // Poses
    private final Pose start = poseFactory.of(56, 10.1249, 90);
    private final Pose point1 = poseFactory.of(56.1932, 22.2898, 89.09);
    private final Pose path2 = poseFactory.of(13.1841, 120.8787, 173.5418);
    private final Pose path2Through1 = poseFactory.of(60.3186, 40.8783, 0);
    private final Pose path2Through2 = poseFactory.of(60.8981, 54.2292, 0);
    private final Pose path2Through3 = poseFactory.of(61.0913, 71.4702, 0);
    private final Pose path2Through4 = poseFactory.of(61.0913, 87.2808, 0);
    private final Pose path2Through5 = poseFactory.of(59.7391, 104.4293, 0);
    private final Pose path2Through6 = poseFactory.of(48.7047, 118.2826, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                // 1. Set initial states (Flower up, intake servos on)

                instant(() -> {
                    setFlowerPos(POS_UP);
                    setIntakeServos(1.0);
                    flywheelOn = true;
                }),
                follow(follower, path1()),
                waitMs(7000),
                instant(() -> {
                    setStage2(1.0, -1);
                    setStage1(1.0, -1);

                }),
                waitMs(5000),

                // 5. Turn everything off at the end
                instant(() -> {
                    flywheelOn = false;
                    flyWheel.setMotorPower(0);
                    setStage1(0.0, -1);
                    setStage2(0.0, -1);
                    setIntakeServos(1);
                }),
                follow(follower, path2())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // Initialize Subsystems
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        stage2Motor = hardwareMap.get(DcMotorEx.class, "stage2Motor");
        leftFlwServo = hardwareMap.get(Servo.class, "leftFlwServo");
        rightFlwServo = hardwareMap.get(Servo.class, "rightFlwServo");
        leftIntServo = hardwareMap.get(CRServo.class, "leftIntServo");
        rightIntServo = hardwareMap.get(CRServo.class, "rightIntServo");

        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        stage2Motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flyWheel = new flywheel();
        flywheel.init(hardwareMap);

        setFlowerPos(POS_UP);

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            if (flywheelOn) {
                flyWheel.setTunedFlyVelocity(TARGET_FLY_VEL);
            } else {
                flyWheel.setMotorPower(0);
            }

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Flywheel RPM", flyWheel.getRPM());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    // --- Helper Methods ---

    private void setFlowerPos(double pos) {
        rightFlwServo.setPosition(1.0 - pos);
        leftFlwServo.setPosition(pos);
    }

    private void setIntakeServos(double power) {
        rightIntServo.setPower(power);
        leftIntServo.setPower(-power);
    }

    /**
     * Controls Stage 1 (intakeMotor) independently
     * @param throttle 0.0 to 1.0
     * @param dir      -1 for normal intake, 1 for reverse
     */
    private void setStage1(double throttle, int dir) {
        intakeMotor.setVelocity(throttle * dir * MAX_STAGE1_VEL);
    }

    /**
     * Controls Stage 2 (stage2Motor) independently
     * @param throttle 0.0 to 1.0
     * @param dir      -1 for normal feed, 1 for reverse
     */
    private void setStage2(double throttle, int dir) {
        stage2Motor.setVelocity((-throttle) * dir * MAX_STAGE2_VEL);
    }

    // --- Paths ---

    public Path path1() {
        return Paths.line(start, point1).tangent();
    }

    public Path path2() {
        return Paths.through(point1, path2Through1, path2Through2, path2Through3, path2Through4, path2Through5, path2Through6, path2).tangent();
    }
}
