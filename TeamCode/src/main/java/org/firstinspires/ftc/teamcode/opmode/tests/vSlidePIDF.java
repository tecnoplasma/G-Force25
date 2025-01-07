package org.firstinspires.ftc.teamcode.opmode.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.common.robot.sensors.Potentiometer;

@TeleOp
@Config
//@Disabled
public class vSlidePIDF extends OpMode {
    private PIDController controller;

    public static double p=0, i=0, d=0;
    public static double f=0;

    public static double target = 0;

    private final double ticks_in_degree = 700/180.0;

    private DcMotorEx vslideLeft;
    private DcMotorEx vslideRight;
//    private Potentiometer linkPot;

    @Override
    public void init() {
        controller = new PIDController(p,i,d);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        vslideLeft = hardwareMap.get(DcMotorEx.class, "slideLeft");
        vslideRight = hardwareMap.get(DcMotorEx.class, "slideRight");
//        linkPot = new Potentiometer(hardwareMap.get(AnalogInput.class,"linkPot"));

        vslideLeft.setDirection(DcMotorEx.Direction.REVERSE);
    }
    @Override
    public void loop() {
        controller.setPID(p,i,d);
        double pid = controller.calculate(vslideLeft.getCurrentPosition(), Math.toRadians(target));
//        double ff=Math.cos(target/linkPot.getAngle())*f;
        double power = pid + f; //f*target


        if (gamepad1.dpad_up) target+=20;
        if (gamepad1.dpad_down) target-=20;
        vslideLeft.setPower(power);
        vslideRight.setPower(power);

        telemetry.addData("pos1 radians ", vslideLeft.getCurrentPosition());
//        telemetry.addData("pos1 degrees", Math.toDegrees(linkPot.getAngle()));
        telemetry.addData("target", target);
        telemetry.update();
    }
}