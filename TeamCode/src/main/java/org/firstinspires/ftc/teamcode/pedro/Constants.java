package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {

    public static ThreeWheelConfig localizerConfig = new ThreeWheelConfig(c -> {
        c.leftEncoderName.set("frontLeftMotor");
        c.rightEncoderName.set("space");
        c.strafeEncoderName.set("intakeMotor");
        c.leftPodY.set(7.0625);
        c.rightPodY.set(-7.0625);
        c.strafePodX.set(-5.0);
        c.forwardTicksToInches.set(0.001979);
        c.strafeTicksToInches.set(0.001979);
        c.turnTicksToRadians.set(0.001979);
        c.leftEncoderDirection.set(Encoder.REVERSE);
        c.rightEncoderDirection.set(Encoder.REVERSE);
        c.strafeEncoderDirection.set(Encoder.FORWARD);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.42144693605786204);
                Controller secondaryTranslationalForward = Controller.proportional(0.1957133816038468);
                Controller primaryTranslationalLateral = Controller.proportional(1.8350713056356722);
                Controller secondaryTranslationalLateral = Controller.proportional(0.4932731736700812);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014136659002946462));
                c.brake.set(Controller.proportionalFeedforward(0.012016160152504493));

                c.headingFeedback.set(Controller.proportional(7.695589340723284));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.09405689516200405, 0.005037475642070053));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08737104630824072, 0.013452349699453867));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0019451323202860345, -3.088282939897051E-5));

                c.maxAchievableForwardVelocity.set(75.46631624893072);
                c.maxAchievableStrafeVelocity.set(57.30042569189717);
                c.naturalForwardDeceleration.set(56.91879830290208);
                c.naturalStrafeDeceleration.set(81.63343860193366);
                c.maxBrakingPower.set(0.15);
            }
    );
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeftMotor");
        c.frontRightName.set("frontRightMotor");
        c.backLeftName.set("backLeftMotor");
        c.backRightName.set("backRightMotor");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.manualBrakeMode.set(true);
    });
    public static Follower create(HardwareMap h) {
        return new Follower(
                new ThreeWheelLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}