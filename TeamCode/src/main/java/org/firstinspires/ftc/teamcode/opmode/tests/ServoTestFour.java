package org.firstinspires.ftc.teamcode.opmode.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.common.robot.sensors.Potentiometer;
import org.firstinspires.ftc.teamcode.common.util.wrappers.JServo;

@Autonomous
//@Disabled
public class ServoTestFour extends LinearOpMode {
    public JServo pitch, pivot, roll, finger;
    public JServo hangLeft,hangRight;
    double pivotpos,pitchpos,rollpos,fingerangle;
    private Potentiometer linkPot;

    private DcMotorEx vslideLeft;
    private DcMotorEx vslideRight;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        finger = new JServo(hardwareMap.get(Servo.class, "grabServo"));
        roll = new JServo(hardwareMap.get(Servo.class, "wristServo"));
        pivot = new JServo(hardwareMap.get(Servo.class, "pivotServo"));
        pitch = new JServo(hardwareMap.get(Servo.class, "pitchServo"));

        hangLeft = new JServo(hardwareMap.get(Servo.class, "hangLeft"));
        hangRight = new JServo(hardwareMap.get(Servo.class,"hangRight"));

        vslideLeft = hardwareMap.get(DcMotorEx.class, "slideLeft");
        vslideLeft.setDirection(DcMotorEx.Direction.REVERSE);

        linkPot = new Potentiometer(hardwareMap.get(AnalogInput.class,"linkPot"));

        roll.setAngularRange(0,Math.toRadians(0),1,Math.toRadians(320));
        pitch.setAngularRange(0,Math.toRadians(-140),1,Math.toRadians(90));
        pivot.setAngularRange(0,Math.toRadians(-114),1,Math.toRadians(99));

        finger.setPosition(0.5);
        roll.setPosition(0);
        pivot.setPosition(0.5);
        pitch.setPosition(0.5);

        fingerangle=0.5;
        pivotpos=90;
        pitchpos=90;
        rollpos=90;
        waitForStart();

        while (!isStopRequested()){

            if (gamepad1.dpad_left){
                pivotpos++;
                pivot.setAngle(Math.toRadians(pivotpos));
                sleep(100);
            }
            if (gamepad1.dpad_right){
                pivotpos--;
                pivot.setAngle(Math.toRadians(pivotpos));
                sleep(100);
            }
            if (gamepad1.y){
                pitchpos++;
                pitch.setAngle(Math.toRadians(pitchpos));
                sleep(100);
            }
            if (gamepad1.a){
                pitchpos--;
                pitch.setAngle(Math.toRadians(pitchpos));
                sleep(100);
            }

            if (gamepad1.x){
                rollpos--;
                roll.setAngle(Math.toRadians(rollpos));
                sleep(10);
            }
            if (gamepad1.b){
                rollpos++;
                roll.setAngle(Math.toRadians(rollpos));
                sleep(10);
            }

            if (gamepad2.x){
                hangRight.setPosition(0);
//                fingerangle=fingerangle-0.01;
//                finger.setPosition(fingerangle);
                sleep(100);
            }
            if (gamepad2.b){
                hangRight.setPosition(1);
//                fingerangle=fingerangle+0.01;
//                finger.setPosition(fingerangle);
                sleep(100);
            }

            if (gamepad2.dpad_up){
                hangRight.setPosition(1);
                hangLeft.setPosition(1);
                sleep(100);
            }
            if (gamepad2.dpad_down){
                hangRight.setPosition(0);
                hangLeft.setPosition(0);
                sleep(100);
            }
            if (gamepad2.dpad_right){
                hangRight.setPosition(0.5);
                hangLeft.setPosition(0.5);
                sleep(100);
            }

            if (gamepad2.a){
                hangLeft.setPosition(0);
                sleep(100);
            }
            if (gamepad2.y){
                hangLeft.setPosition(1);
                sleep(100);
            }

//            if (gamepad2.left_trigger!=0){
//                hangLeft.setPosition(gamepad2.left_trigger);
//                hangRight.setPosition(gamepad2.left_trigger);
//                sleep(100);
//            }
//            if (gamepad2.right_trigger!=0){
//                hangLeft.setPosition(gamepad2.right_trigger);
//                hangRight.setPosition(gamepad2.right_trigger);
//                sleep(100);
//            }

            telemetry.addData("pitch",pitchpos);
            telemetry.addData("pivbot", pivotpos);
            telemetry.addData("roll",rollpos);
            telemetry.addData("finger",fingerangle);
            telemetry.addData("pos1 radians ", linkPot.getAngle());
            telemetry.addData("pos1 degrees", Math.toDegrees(linkPot.getAngle()));
            telemetry.addData("slideLeftr", vslideLeft.getCurrentPosition());
            telemetry.update();
        }
    }
}
