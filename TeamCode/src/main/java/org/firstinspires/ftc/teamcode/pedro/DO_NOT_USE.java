package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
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

@Autonomous(name = "DO_NOT_USE", group = "Autonomous")
public class DO_NOT_USE extends LinearOpMode {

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

    // Poses
    private final Pose start = poseFactory.of(61.6021, 8, 90);
    private final Pose point1 = poseFactory.of(61.602, 7.6085, 89.9978);
    private final Pose path1Start = poseFactory.of(61.602, 7.6085, 90);
    private final Pose point2 = poseFactory.of(58.7044, 107.5014, 90);
    private final Pose point3Start = poseFactory.of(58.7044, 107.5014, 90);
    private final Pose point3 = poseFactory.of(47.1538, 121.3385, 90);
    private final Pose point4 = poseFactory.of(47.2505, 131.0471, 89.429);
    private final Pose point5Start = poseFactory.of(47.2505, 131.0471, 90);
    private final Pose point5 = poseFactory.of(56.8581, 118.5032, 270);
    private final Pose point6 = poseFactory.of(10.1772, 118.1983, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                // 1. Set initial states (Flower up, intake servos on)

                instant(() -> {
                    setFlowerPos(POS_UP);
                    setIntakeServos(1.0);
                    flyWheel.setTunedFlyVelocity(TARGET_FLY_VEL);
                }),
                follow(follower, path1()),
                waitMs(4000),
                instant(() -> {
                    setStage2(1.0, -1);
                    setStage1(1.0, -1);

                }),
                waitMs(5000),


                // 2. Drive path1_2 while spinning up flywheel AND running Stage 1 only
                parallel(
                        follow(follower, path1_2()),
                        instant(() -> {
                            flyWheel.setTunedFlyVelocity(TARGET_FLY_VEL);
                            setStage1(1.0, -1); // Collects without feeding into flywheel yet
                        })
                ),

                // 3. Fire: Run Stage 2 to push game piece into the spinning flywheel
                instant(() -> setStage2(1.0, -1)),
                waitMs(1000),

                // Stop both intake stages after shooting
                instant(() -> {
                    setStage1(0.0, -1);
                    setStage2(0.0, -1);
                }),

                follow(follower, path3()),
                follow(follower, path4()),

                // 4. Lower flower ramp
                instant(() -> setFlowerPos(POS_DOWN)),
                waitMs(0.5),

                follow(follower, path5()),
                follow(follower, path6()),

                // 5. Turn everything off at the end
                instant(() -> {
                    flyWheel.setMotorPower(0);
                    setStage1(0.0, -1);
                    setStage2(0.0, -1);
                    setIntakeServos(0.0);
                })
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
        return Paths.line(start, point1).constant(start);
    }

    public Path path1_2() {
        return Paths.line(path1Start, point2).linear(path1Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).tangent();
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).constant(point6);
    }
}
