package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

public class ThreeWheelTuner extends Procedure {

    private static String leftEncoderName = "frontLeftMotor";
    private static String rightEncoderName = "frontRightMotor";
    private static String strafeEncoderName = "intakeMotor";
    private static String frontLeftName = "frontLeftMotor";
    private static String backLeftName = "backLeftMotor";
    private static String frontRightName = "frontRightMotor";
    private static String backRightName = "backRightMotor";

    public ThreeWheelTuner() {
        super("Three Wheel Tuner - Team 27831 - Gerrit", "Tune three odometry pods");
    }

    @Override
    public void run() throws InterruptedException {
        Inputs setup = inputs("Encoder Setup",
                "Set the motor ports that the three odometry encoders are plugged into.");
        Inputs.Field<String> leftEncoder = setup.s("Left Encoder Motor Name").withDefault("frontLeftMotor");
        Inputs.Field<String> rightEncoder = setup.s("Right Encoder Motor Name").withDefault("frontRightMotor");
        Inputs.Field<String> strafeEncoder = setup.s("Strafe Encoder Motor Name").withDefault("intakeMotor");
        Inputs.Field<String> frontLeft = setup.s("Front Left Drive Motor Name").withDefault("frontLeftMotor");
        Inputs.Field<String> backLeft = setup.s("Back Left Drive Motor Name").withDefault("backLeftMotor");
        Inputs.Field<String> frontRight = setup.s("Front Right Drive Motor Name").withDefault("frontRightMotor");
        Inputs.Field<String> backRight = setup.s("Back Right Drive Motor Name").withDefault("backRightMotor");
        awaitInputs(setup);
        leftEncoderName = leftEncoder.get();
        rightEncoderName = rightEncoder.get();
        strafeEncoderName = strafeEncoder.get();
        frontLeftName = frontLeft.get();
        backLeftName = backLeft.get();
        frontRightName = frontRight.get();
        backRightName = backRight.get();

        Inputs resolution = inputs("Encoder Resolution Identification",
                "Set a positive push distance in inches. Keep the robot straight during each push.");
        Inputs.Field<Double> distance = resolution.d("Distance").withDefault(48.0);
        awaitInputs(resolution);
        if (!(distance.get() > 0.0)) {
            abort("Enter a positive distance in inches.");
            return;
        }

        List<Double> left = measure("Left", distance.get());
        if (left == null) {
            return;
        }
        List<Double> right = measure("Right", distance.get());
        if (right == null) {
            return;
        }
        List<Double> strafe = measure("Strafe", distance.get());
        if (strafe == null) {
            return;
        }

        double leftTicksPerInch = left.get(0);
        double rightTicksPerInch = right.get(0);
        double strafeTicksPerInch = strafe.get(0);
        double forwardTicksPerInch = 2.0 / (1.0 / leftTicksPerInch + 1.0 / rightTicksPerInch);

        double forward = 1.0 / forwardTicksPerInch;
        double lateral = 1.0 / strafeTicksPerInch;

        List<Double> leftOffsets = runOpMode(new ThreeWheelOffsets(
                true, forward, lateral, left.get(1), right.get(1), strafe.get(1)));
        if (leftOffsets == null) {
            abort("Left stage ended without parallel pod travel. Rotate 180 degrees CCW, then press Stop.");
            return;
        }
        List<Double> rightOffsets = runOpMode(new ThreeWheelOffsets(
                false, forward, lateral, left.get(1), right.get(1), strafe.get(1)));

        if (rightOffsets == null) {
            abort("Right stage ended without parallel pod travel. Rotate 180 degrees CCW, then press Stop.");
            return;
        }
        ThreeWheelConfig config = config(true, forward, lateral,
                left.get(1), right.get(1), strafe.get(1));
        config.leftPodY.set(leftOffsets.get(0));
        config.rightPodY.set(rightOffsets.get(0));
        config.turnTicksToRadians.set(forward);

        Double turn = runOpMode(new ThreeWheelTurn(config));
        if (turn == null) {
            abort("Turn stage ended without positive rotation. Rotate 360 degrees CCW, then press Stop.");
            return;
        }
        double strafeX = (leftOffsets.get(1) + rightOffsets.get(1)) / 2.0 * turn / lateral;

        result("leftEncoderName", leftEncoderName);
        result("rightEncoderName", rightEncoderName);
        result("strafeEncoderName", strafeEncoderName);
        result("leftPodY", leftOffsets.get(0));
        result("rightPodY", rightOffsets.get(0));
        result("strafePodX", strafeX);
        result("leftTicksPerInch", leftTicksPerInch);
        result("rightTicksPerInch", rightTicksPerInch);
        result("forwardTicksPerInch", forwardTicksPerInch);
        result("strafeTicksPerInch", strafeTicksPerInch);
        result("forwardTicksToInches", forward);
        result("strafeTicksToInches", lateral);
        result("turnTicksToRadians", turn);
        result("leftEncoderDirection", direction(left.get(1)));
        result("rightEncoderDirection", direction(right.get(1)));
        result("strafeEncoderDirection", direction(strafe.get(1)));

        code(Language.JAVA,
                "public static ThreeWheelConfig localizerConfig = new ThreeWheelConfig(c -> {\n" +
                        "    c.leftEncoderName.set(\"" + leftEncoderName + "\");\n" +
                        "    c.rightEncoderName.set(\"" + rightEncoderName + "\");\n" +
                        "    c.strafeEncoderName.set(\"" + strafeEncoderName + "\");\n" +
                        "    c.leftPodY.set(" + leftOffsets.get(0) + ");\n" +
                        "    c.rightPodY.set(" + rightOffsets.get(0) + ");\n" +
                        "    c.strafePodX.set(" + strafeX + ");\n" +
                        "    c.forwardTicksToInches.set(" + forward + ");\n" +
                        "    c.strafeTicksToInches.set(" + lateral + ");\n" +
                        "    c.turnTicksToRadians.set(" + turn + ");\n" +
                        "    c.leftEncoderDirection.set(" + direction(left.get(1)) + ");\n" +
                        "    c.rightEncoderDirection.set(" + direction(right.get(1)) + ");\n" +
                        "    c.strafeEncoderDirection.set(" + direction(strafe.get(1)) + ");\n" +
                        "});");
    }

    private List<Double> measure(String pod, double distance) throws InterruptedException {
        ThreeWheelResolution opMode = new ThreeWheelResolution(pod, distance);
        List<Double> measured = runOpMode(opMode);
        if (measured == null) {
            abort(pod + " stage failed! " + opMode.lastDebug);
            return null;
        }
        return measured;
    }

    static String direction(double direction) {
        return direction == Encoder.REVERSE ? "Encoder.REVERSE" : "Encoder.FORWARD";
    }

    static ThreeWheelConfig config(boolean left, double forward, double strafe,
                                   double leftDirection, double rightDirection, double strafeDirection) {
        return new ThreeWheelConfig(c -> {
            c.leftEncoderName.set(leftEncoderName);
            c.rightEncoderName.set(rightEncoderName);
            c.strafeEncoderName.set(strafeEncoderName);
            c.leftPodY.set(left ? 0.0 : 1.0);
            c.rightPodY.set(left ? -1.0 : 0.0);
            c.strafePodX.set(0.0);
            c.forwardTicksToInches.set(forward);
            c.strafeTicksToInches.set(strafe);
            c.turnTicksToRadians.set(0.0);
            c.leftEncoderDirection.set(leftDirection);
            c.rightEncoderDirection.set(rightDirection);
            c.strafeEncoderDirection.set(strafeDirection);
        });
    }


    static ThreeWheelLocalizer localizer(HardwareMap map, ThreeWheelConfig config) {
        for (String name : new String[]{frontLeftName, backLeftName, frontRightName, backRightName}) {
            DcMotorEx motor = map.tryGet(DcMotorEx.class, name);
            if (motor == null) {
                continue;
            }
            motor.setPower(0);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        for (String encName : new String[]{leftEncoderName, rightEncoderName, strafeEncoderName}) {
            DcMotorEx enc = map.tryGet(DcMotorEx.class, encName);
            if (enc != null) {
                enc.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
        }
        ThreeWheelLocalizer loc = new ThreeWheelLocalizer(map, config);
        for (LynxModule hub : map.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        return loc;
    }

    class ThreeWheelResolution extends TuningOpMode<List<Double>> {

        String pod;
        double distance;
        volatile String lastDebug = "opMode did not finish";

        ThreeWheelResolution(String pod, double distance) {
            super(pod + " Encoder Resolution and Direction",
                    "After Start, push the robot " + (pod.equals("Strafe") ? "left " : "forward ") +
                            distance + " inches exactly without turning. Stop moving, press Stop to save this measurement.", true);
            this.pod = pod;
            this.distance = distance;
        }

        @Override
        protected List<Double> runTuningOpMode() {
            for (String name : new String[]{frontLeftName, backLeftName, frontRightName, backRightName}) {
                DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);
                if (motor != null) {
                    motor.setPower(0);
                    motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                }
            }

            List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
            for (LynxModule hub : hubs) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }

            DcMotorEx leftEnc = hardwareMap.get(DcMotorEx.class, leftEncoderName);
            DcMotorEx rightEnc = hardwareMap.get(DcMotorEx.class, rightEncoderName);
            DcMotorEx strafeEnc = hardwareMap.get(DcMotorEx.class, strafeEncoderName);

            leftEnc.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            rightEnc.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            strafeEnc.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

            DcMotorEx targetEnc = pod.equals("Left") ? leftEnc
                    : pod.equals("Right") ? rightEnc
                    : strafeEnc;
            String targetName = pod.equals("Left") ? leftEncoderName
                    : pod.equals("Right") ? rightEncoderName
                    : strafeEncoderName;

            waitForStart();

            int startL = leftEnc.getCurrentPosition();
            int startR = rightEnc.getCurrentPosition();
            int startS = strafeEnc.getCurrentPosition();
            int startTicks = targetEnc.getCurrentPosition();

            int endL = startL, endR = startR, endS = startS, endTicks = startTicks;
            int loops = 0;

            while (!isStopRequested()) {
                for (LynxModule hub : hubs) {
                    hub.clearBulkCache();
                }
                endL = leftEnc.getCurrentPosition();
                endR = rightEnc.getCurrentPosition();
                endS = strafeEnc.getCurrentPosition();
                endTicks = targetEnc.getCurrentPosition();
                loops++;
            }

            double movement = endTicks - startTicks;
            lastDebug = "target=" + targetName
                    + " | dL=" + (endL - startL)
                    + " dR=" + (endR - startR)
                    + " dS=" + (endS - startS)
                    + " | loops=" + loops;

            if (movement == 0.0) {
                return null;
            }
            return List.of(Math.abs(movement / distance), movement < 0 ? Encoder.REVERSE : Encoder.FORWARD);
        }
    }

    class ThreeWheelOffsets extends TuningOpMode<List<Double>> {

        boolean left;
        double forward;
        double strafe;
        double leftDirection;
        double rightDirection;
        double strafeDirection;

        ThreeWheelOffsets(boolean left, double forward, double strafe,
                          double leftDirection, double rightDirection, double strafeDirection) {
            super((left ? "Left" : "Right") + " Pod Offset Identification",
                    "After Start, rotate exactly 180 degrees counterclockwise about the robot center. " +
                            "Keep that center fixed. Stop moving, press Stop to save this measurement.", true);
            this.left = left;
            this.forward = forward;
            this.strafe = strafe;
            this.leftDirection = leftDirection;
            this.rightDirection = rightDirection;
            this.strafeDirection = strafeDirection;
        }

        @Override
        protected List<Double> runTuningOpMode() {
            ThreeWheelConfig config = ThreeWheelTuner.config(left, forward, strafe,
                    leftDirection, rightDirection, strafeDirection);
            ThreeWheelLocalizer localizer = ThreeWheelTuner.localizer(hardwareMap, config);
            List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
            localizer.setPose(new Pose(0, 0));
            localizer.update();
            Pose position = null;

            waitForStart();
            while (!isStopRequested()) {
                for (LynxModule hub : hubs) {
                    hub.clearBulkCache();
                }
                localizer.update();
                position = localizer.pose();
            }

            if (position == null) {
                return null;
            }
            return List.of(-position.x() / Math.PI, position.y() / Math.PI);
        }
    }

    class ThreeWheelTurn extends TuningOpMode<Double> {

        ThreeWheelConfig config;

        ThreeWheelTurn(ThreeWheelConfig config) {
            super("Turn Multiplier Identification",
                    "After Start, rotate exactly 360 degrees counterclockwise. " +
                            "Stop moving, press Stop to save this measurement.", true);
            this.config = config;
        }

        @Override
        protected Double runTuningOpMode() {
            ThreeWheelLocalizer localizer = ThreeWheelTuner.localizer(hardwareMap, config);
            List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
            localizer.setPose(new Pose(0, 0));
            localizer.update();
            double startHeading = localizer.getTotalHeading();
            Double heading = null;

            waitForStart();
            while (!isStopRequested()) {
                for (LynxModule hub : hubs) {
                    hub.clearBulkCache();
                }
                localizer.update();
                heading = localizer.getTotalHeading();
            }

            if (heading == null || heading <= startHeading) {
                return null;
            }
            return config.turnTicksToRadians.get() * (2.0 * Math.PI) / (heading - startHeading);
        }
    }}