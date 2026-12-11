package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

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

@Autonomous(name = "OUTSIDE_HIVE_4_BALL_WIP", group = "Autonomous")
public class OUTSIDE_HIVE_4_BALL_WIP extends LinearOpMode {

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
    private final Pose start = poseFactory.of(60.443, 9.159, 90);
    private final Pose point1 = poseFactory.of(60.3632, 27.5055, 90.2494);
    private final Pose path1Start = poseFactory.of(60.3632, 27.5055, 90);
    private final Pose path1 = poseFactory.of(33.4321, 21.1256, 50);
    private final Pose point3 = poseFactory.of(10.1416, 9.0792, 270);
    private final Pose point3Control1 = poseFactory.of(7.1957, 20.4282, 0);
    private final Pose point4 = poseFactory.of(18.7379, 25.9336, 270);
    private final Pose point5Start = poseFactory.of(18.7379, 25.9336, 270);
    private final Pose point5 = poseFactory.of(35.4474, 22.0218, 50);
    private final Pose point6 = poseFactory.of(14.0051, 122.1826, -175.6013);
    private final Pose point6Control1 = poseFactory.of(29.3625, 117.1118, 0);
    private final Pose point6Control2 = poseFactory.of(37.8621, 124.0178, 0);
    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                // 1. Set initial states (Flower up, intake servos on)

                instant(() -> {
                    setFlowerPos();
                    setIntakeServos(1.0);
                    flywheelOn = true;
                }),
                follow(follower, path1()),
                follow(follower, path2()),

                waitMs(3000),
                instant(() -> {
                    setStage2(1.0, -1);
                    setStage1(1.0, -1);

                }),
                waitMs(5000),

                instant(() -> {
                    setStage2(0, -1);
                    setStage1(1.0, -1);

                }),

                follow(follower, path3()),
                waitMs(1500),
                instant(() -> {
                    setStage2(0, -1);
                    setStage1(0, -1);

                }),
                follow(follower, path4()),
                follow(follower, path5()),
                instant(() -> {
                    setStage2(1, -1);
                    setStage1(0, -1);

                }),
                waitMs(1000),
                instant(() -> {
                    setStage2(1, -1);
                    setStage1(1, -1);

                }),
                waitMs(2000),

                // 5. Turn everything off at the end
                instant(() -> {
                    flywheelOn = false;
                    flyWheel.setMotorPower(0);
                    setStage1(0.0, -1);
                    setStage2(0.0, -1);
                    setIntakeServos(1);
                }),
                follow(follower, path5())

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

    private void setFlowerPos() {
        rightFlwServo.setPosition(0.90);
        leftFlwServo.setPosition(0.1);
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
        return Paths.line(path1Start, path1).linear(path1Start, path1);
    }

    public Path path3() {
        return Paths.curve(path1, point3Control1, point3).constant(point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).constant(point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.curve(point5, point6Control1, point6Control2, point6).tangent();
    }
}
