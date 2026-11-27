package org.firstinspires.ftc.teamcode.flyWheelStuff;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/*
    Flywheel class to make using flywheels easier in other programs

    attributes:
    Map: Hardware Map for initializing motors
    flyWheelMotor: the motor
    encoderCPM: the clicks per revolution on the encoder, used for clicks-rpm conversions
    gearRatio: the gear ratio slapped onto the motors
    kS: Static friction, the basic force applied to simply get the wheel moving
    kV: Kinetic friction or something like that, the force that needs to be added to the static friction to keep the flywheel moving at a constant speed
    kP: Proportional, the sensitivity of the flywheel's adjustments when it notices it is under/over the value required

    methods:
    init(hardwareMap Map): initializes the flywheel class

 */
public class flywheel {
    private static DcMotorEx flyWheelMotor;
    private int encoderCPM = 28; // 28 clicks per revolution on our REV motors
    private double gearRatio = 1; // 1:1 gear ratio
    public static double kS = 0.08740; // MUST MUST MUST MUST MUST SET THIS VALUE ONCE IT IS FOUND THROUGH TESTING
    public static double kV = 0.00022; // MUST MUST MUST MUST MUST SET THIS VALUE ONCE IT IS FOUND THROUGH TESTING
    public static double kP = 0.00499; // our doubles (will be defined later once the values are EXTREMELY FINE TUNED)




    public static void init(HardwareMap Map) {
        flyWheelMotor = Map.get(DcMotorEx.class, "flyWheelMotor");

        flyWheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // because we are doing our own motor controls distinct from regular PIDF we actually can't run using the encoder
        //flyWheelMotor.setDirection(DcMotorSimple.Direction.REVERSE); // our flywheel motor has to be reversed
    }
    public double getTicksPerSecond(){
        return flyWheelMotor.getVelocity();
    }

    public double getRPM(){
        return ((getTicksPerSecond()/encoderCPM) * 60) / gearRatio;
    }
    public void setMotorPower(double power){
        flyWheelMotor.setPower(power);
    }
    public void setTunedFlyVelocity (double goalRPM){
        double feedForward = kV * goalRPM + kS; // calculating what is needed to get up to speed
        double error = goalRPM - (this.getRPM()); // how far off are we?
        double feedBack = kP * error; // multiplying that by proportional to get the power we need to supply to fix our error
        flyWheelMotor.setPower(feedForward + feedBack);

    }

}


