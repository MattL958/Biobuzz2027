package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrive;

@TeleOp
public class BiobuzzFlywheel extends OpMode {
    private Servo flywheel_servo;
    double servoPos;

    private DcMotorEx flywheel;
    private DcMotorEx intake;
    private DcMotorEx transfer;
    private DcMotorEx turret;
    double flywheelPower;
    double flywheelVel;
    double targetVelocity;
    double ks,kv,kp;
    double flywheelError;
    private NormalizedColorSensor color_sensor;
    private DistanceSensor distance_sensor;
    NormalizedRGBA colors;
    String ballType;
    boolean ballIsThere;
    ElapsedTime ballTimer = new ElapsedTime();
    double forward,strafe,rotate;
    GoBildaPinpointDriver pinpoint;
    MecanumDrive drive = new MecanumDrive();
    private IMU imu;
    @Override
    public void init(){
        flywheel_servo = hardwareMap.get(Servo.class, "flywheel_servo");

        servoPos = 0;

        drive.init(hardwareMap);

        imu = hardwareMap.get(IMU.class,"imu");
        RevHubOrientationOnRobot RevOrientation = new RevHubOrientationOnRobot( //defines paramaters for IMU. Logo direction and USB
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT);



        imu.initialize(new IMU.Parameters(RevOrientation));

        imu.resetYaw();

        flywheel = hardwareMap.get(DcMotorEx.class,"flywheel");
        flywheel.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        flywheel.setDirection(DcMotorEx.Direction.REVERSE);

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        intake.setDirection(DcMotorEx.Direction.FORWARD);

        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        transfer.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setDirection(DcMotorEx.Direction.FORWARD);

        turret = hardwareMap.get(DcMotorEx.class,"turret");
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turret.setDirection(DcMotorSimple.Direction.FORWARD);

        color_sensor = hardwareMap.get(NormalizedColorSensor.class,"color_sensor");
        color_sensor.setGain(2.0f); //intensifies low reading. f is for float. setgain takes float, not double.

        distance_sensor = hardwareMap.get(DistanceSensor.class, "color_sensor");

        flywheelPower = 0.8;

        targetVelocity = 1500;

    }

    @Override
    public void start(){
        ballTimer.reset();
    }
    @Override
    public void loop() {

        telemetry.update();


        forward = gamepad1.left_stick_y;
        strafe = -gamepad1.left_stick_x;
        rotate = -gamepad1.right_stick_x;

        drive.driveFieldRelative(forward, strafe, rotate,imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));

        if (gamepad1.aWasPressed()) { //change these controls next bc ts bs
            servoPos = 0.1;
        }
        if (gamepad1.bWasPressed()) {
            servoPos = 0.6;
        }

        if (gamepad1.dpadUpWasPressed()) {
            targetVelocity += 20;
        }
        if (gamepad1.dpadDownWasPressed()) {
            targetVelocity -= 20;
        }


        if(gamepad1.right_bumper){
            intake.setPower(1.0);
            transfer.setPower(1.0);
        } else if(gamepad1.right_trigger_pressed){
            intake.setPower(1.0);
            transfer.setPower(0.0);
        } else {
            intake.setPower(0.0);
            transfer.setPower(0.0);
        }

        //power 0.8 -> 1900 vel
        ks = 0.00075;
        kv = 0.000425;
        kp = 0.001;
        flywheelVel = -flywheel.getVelocity();
        flywheelError = targetVelocity - flywheelVel;
        flywheel.setPower(ks + kv*targetVelocity + kp*flywheelError);
        flywheel_servo.setPosition(servoPos);

        colors = color_sensor.getNormalizedColors();
        telemetry.addData("Red", "%.3f", colors.red);
        telemetry.addData("Green", "%.3f", colors.green);
        telemetry.addData("Blue", "%.3f", colors.blue);
        telemetry.addData("Distance",distance_sensor.getDistance(DistanceUnit.MM));

        ballIsThere = distance_sensor.getDistance(DistanceUnit.MM) < 20; //true if ball is within 20mm/2cm
        if (!ballIsThere) {
            ballTimer.reset(); // resets ballTimer if a ball leaves the sensor. prevents immediate balltype reassignment
        }
        //when ballIsThere if false, also set kick up motors to 0 for like half a second or something
        //or perhaps a short time after ballIsThere is false: depends on how far the sensor is from the flywheel
        //this lets the servo move
        //may need to tune timer value because it also has delay from the ballTimer


        if(ballIsThere && ballTimer.milliseconds() > 500){ //makes sure the servo holds state when the ball is moving between sensor and flywheel. may need to tune this value
            if((colors.red > 1.5 * colors.green && colors.red > 2 * colors.blue) || (colors.blue > 2 * colors.red && colors.blue > 2 * colors.green)) {
                //if ball is red or blue
                ballType = "Nectar";
            } else if (colors.red > 1.5 * colors.blue && colors.green > 2 * colors.blue){
                //if ball is yellow
                ballType = "Pollen";
            }
        }



        telemetry.addData("Ball Type", ballType);
        telemetry.addData("Ball Timer", ballTimer);
        telemetry.addData("Ball is There",ballIsThere);

        telemetry.addData("flywheelpower",flywheelPower);
        telemetry.addData("flywheelvel",flywheelVel);
        telemetry.addData("targetvel",targetVelocity);
        telemetry.addData("servopos",servoPos);

        turret.setPower(gamepad1.left_stick_y);
        telemetry.addData("Relative Turret Angle",turret.getCurrentPosition());





    }
}
