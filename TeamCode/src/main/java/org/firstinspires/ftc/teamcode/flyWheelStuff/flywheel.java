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
    private static Servo hoodServo;

    private int encoderCPM = 28; // 28 clicks per revolution on our REV motors
    private double gearRatio = 1; // 1:1 gear ratio
    private double hoodRatio = 38 / 300; // our hood servo has 38 teeth to the hood's 300 (if completed)
    private double hoodOffset = 5; // the offset of the hoodangle onto the projected angle determined by servoPos * ratio
    private double kS, kV, kP; // our doubles (will be defined later once the values are EXTREMELY FINE TUNED)

    /*
        init method, must be called after class is created
     */
    public static void init(HardwareMap Map){
        flyWheelMotor = Map.get(DcMotorEx.class, "flyWheelMotor");

        flyWheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // because we are doing our own motor controls distinct from regular PIDF we actually can't run using the encoder
        flyWheelMotor.setDirection(DcMotorSimple.Direction.REVERSE); // our flywheel motor has to be reversed

        hoodServo = Map.servo.get("hoodServo"); // grabbing our servo
    }

    /*
        getTicksPerSecond, a method which returns the ticks per second returned by the encoder
     */
    public double getTicksPerSecond(){
        return flyWheelMotor.getVelocity();
    }

    /*
        getRPM, same function as before but converts the speed returned from Ticks/s to RPM
     */
    public double getRPM(){
        return ((getTicksPerSecond()/encoderCPM) * 60) / gearRatio;
    }

    /*
        setMotorPower, takes a double and sets the power of the motors to it

        This one will primarily be used for testing, and another velocity function made later that sets the velocity of the flywheel WITH TUNING
     */
    public void setMotorPower(double power){
        flyWheelMotor.setPower(power);
    }

    /*
        getHoodAngle, returns the angle of the hood by obtaining the angle of the servo (in degrees)
     */
    public double getHoodAngle() {
        return hoodServo.getPosition() * 180 / Math.PI * hoodRatio + hoodOffset; // multiplies the servo'e rotation by the hood's and then adds the offset
    }

    /*
        setHoodAngle, allows the user to set the desired angle of the hood, rather than that of the servo (must be converted to radians)
     */
    public void setHoodAngle(double pos) {
        hoodServo.setPosition((pos - hoodOffset) / hoodRatio * Math.PI / 180); // does the opposite math of our getter function to obtain the servo angle required
    }
}


