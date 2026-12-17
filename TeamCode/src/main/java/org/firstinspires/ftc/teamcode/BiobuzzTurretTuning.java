package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrive;

@TeleOp
public class BiobuzzTurretTuning extends OpMode {
    private DcMotorEx turret;
    GoBildaPinpointDriver pinpoint;
    double kp,kd,ki;
    double forward, strafe, rotate;
    double goalx,goaly,goalAngle;
    double ticksPerRev;
    double relAngle,absAngle; //relative and absolute turret angles
    MecanumDrive drive = new MecanumDrive();
    @Override
    public void init(){
        drive.init(hardwareMap);

        turret = hardwareMap.get(DcMotorEx.class,"turret");
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setDirection(DcMotor.Direction.FORWARD);

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        configurePinpoint();
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));

        ticksPerRev = 2255.4;
    }

    @Override
    public void loop(){
        pinpoint.update();
        telemetry.update();
        Pose2D pose2D = pinpoint.getPosition();

        forward = gamepad1.left_stick_y;
        strafe = -gamepad1.left_stick_x;
        rotate = -gamepad1.right_stick_x;

        drive.driveFieldRelative(forward, strafe, rotate,pose2D.getHeading(AngleUnit.RADIANS));

        if(gamepad1.dpad_up){
            turret.setPower(0.5);
        } else if (gamepad1.dpad_down){
            turret.setPower(-0.5);
        } else {
            turret.setPower(0.0);
        }

        telemetry.addData("X coordinate (IN)", pose2D.getX(DistanceUnit.INCH));
        telemetry.addData("Y coordinate (IN)", pose2D.getY(DistanceUnit.INCH));
        telemetry.addData("Heading angle (DEGREES)",pose2D.getHeading(AngleUnit.DEGREES));

        if(gamepad1.yWasPressed()){
            // You could use readings from April Tags here to give a new known position to the pinpoint
            //pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
            pinpoint.resetPosAndIMU();
        }


        relAngle = (turret.getCurrentPosition() * 360/ticksPerRev) % 360;
        if(relAngle<0){
            relAngle = 360 + relAngle;
        }
        telemetry.addData("Turret Relative Angle",relAngle);

        absAngle = relAngle + pose2D.getHeading(AngleUnit.DEGREES);
        if (absAngle > 180){
            absAngle -= 360; //190 becomes -170
        } else if (absAngle < -180){
            absAngle += 360; //-190 becomes 170
        }

        telemetry.addData("Turret Absolute Angle",absAngle);

        goalx = 64.5;
        goaly = 0;

        goalAngle = Math.toDegrees(Math.atan2(goaly - pose2D.getY(DistanceUnit.INCH), goalx - pose2D.getX(DistanceUnit.INCH)));
        telemetry.addData("Goal Angle: ", goalAngle);
    }

    public void configurePinpoint(){
        /*
         *  Set the odometry pod positions relative to the point that you want the position to be measured from.
         *
         *  The X pod offset refers to how far sideways from the tracking point the X (forward) odometry pod is.
         *  Left of the center is a positive number, right of center is a negative number.
         *
         *  The Y pod offset refers to how far forwards from the tracking point the Y (strafe) odometry pod is.
         *  Forward of center is a positive number, backwards is a negative number.
         */
        pinpoint.setOffsets(63, -170, DistanceUnit.MM); //these are tuned for 3110-0002-0001 Product Insight #1

        /*
         * Set the kind of pods used by your robot. If you're using goBILDA odometry pods, select either
         * the goBILDA_SWINGARM_POD, or the goBILDA_4_BAR_POD.
         * If you're using another kind of odometry pod, uncomment setEncoderResolution and input the
         * number of ticks per unit of your odometry pod.  For example:
         *     pinpoint.setEncoderResolution(13.26291192, DistanceUnit.MM);
         */
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        /*
         * Set the direction that each of the two odometry pods count. The X (forward) pod should
         * increase when you move the robot forward. And the Y (strafe) pod should increase when
         * you move the robot to the left.
         */
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);

        /*
         * Before running the robot, recalibrate the IMU. This needs to happen when the robot is stationary
         * The IMU will automatically calibrate when first powered on, but recalibrating before running
         * the robot is a good idea to ensure that the calibration is "good".
         * resetPosAndIMU will reset the position to 0,0,0 and also recalibrate the IMU.
         * This is recommended before you run your autonomous, as a bad initial calibration can cause
         * an incorrect starting value for x, y, and heading.
         */
        pinpoint.resetPosAndIMU();
    }
}
