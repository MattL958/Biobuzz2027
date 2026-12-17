package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp

public class BiobuzzTurret extends OpMode {
    private DcMotorEx turret;

    @Override
    public void init(){
        turret = hardwareMap.get(DcMotorEx.class,"turret");
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    @Override
    public void loop(){
        turret.setPower(gamepad1.left_stick_y);

        telemetry.addData("Relative Angle",turret.getCurrentPosition());
    }
}
