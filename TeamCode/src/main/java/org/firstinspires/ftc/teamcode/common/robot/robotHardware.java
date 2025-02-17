package org.firstinspires.ftc.teamcode.common.robot;

import com.acmerobotics.roadrunner.ftc.Encoder;
import com.acmerobotics.roadrunner.ftc.OverflowEncoder;
import com.acmerobotics.roadrunner.ftc.PositionVelocityPair;
import com.acmerobotics.roadrunner.ftc.RawEncoder;
import com.arcrobotics.ftclib.command.Subsystem;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.LED;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.LynxConstants;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.common.IntoTheDeepConstants;
import org.firstinspires.ftc.teamcode.common.pathing.localization.FusionLocalizer;
import org.firstinspires.ftc.teamcode.common.pathing.localization.PoseUpdater;
import org.firstinspires.ftc.teamcode.common.robot.sensors.LimitSwitch;
import org.firstinspires.ftc.teamcode.common.robot.sensors.Potentiometer;
import org.firstinspires.ftc.teamcode.common.robot.sensors.Sensors;
import org.firstinspires.ftc.teamcode.common.subsystem.armSubsystem;
import org.firstinspires.ftc.teamcode.common.subsystem.followerSubsystem;
import org.firstinspires.ftc.teamcode.common.subsystem.hangSubsystem;
import org.firstinspires.ftc.teamcode.common.subsystem.linkageSubsystem;
import org.firstinspires.ftc.teamcode.common.subsystem.neevsPathingSubsystem;
import org.firstinspires.ftc.teamcode.common.util.wrappers.JActuator;
import org.firstinspires.ftc.teamcode.common.util.wrappers.JServo;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;

import javax.annotation.concurrent.GuardedBy;

//@Photon
public class robotHardware {

    // FINISH THE PERiODIC SUPPLIER CODE FOR CURRENT SENSORS AND CONTROL HUB BaTTERY WITH PHOTONCORE FIX THE ERROR

    private HardwareMap hardwareMap;
    private static robotHardware instance = null;
    private boolean enabled;

    public JServo pitch, pivot, roll, grabber;
    public JServo hangLeft,hangRight;
    public DcMotorEx leftFront, leftRear, rightFront, rightRear;
    public List<DcMotorEx> driveMotors;
    public DcMotorEx linkageMotor, leftSlideMotor, rightSlideMotor;
    public RevColorSensorV3 leftColorSensor, rightColorSensor;
    public Encoder par0, par1, perp;
//    public AnalogDistanceSensor USLeft, USRight, USFront;
    public Potentiometer linkPot;
    public JActuator lift,linkage;
    public LimitSwitch leftLimit, rightLimit;
    public LED LEDRightRed,LEDRightGreen,LEDRightFrontRed,LEDRightFrontGreen,LEDLeftGreen,LEDLeftRed,LEDLeftFrontGreen,LEDLeftFrontRed;

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    private ArrayList<Subsystem> subsystems;

    public armSubsystem armSub;
    public linkageSubsystem linkageSub;
    public neevsPathingSubsystem neevPathing;
    public followerSubsystem follower;
    public hangSubsystem hangSub;
    public List<LynxModule> modules;
    public LynxModule CONTROL_HUB;

//    public PhotonLynxVoltageSensor battery;

    public VoltageSensor battery;
    private final Object imuLock = new Object();
    @GuardedBy("imuLock")
    public IMU imu;
    private Thread imuThread;
    private double imuAngle = 0;
    private double imuOffset = 0;
    private double startOffset = 0;
    public FusionLocalizer localizer;
    public PoseUpdater poseUpdater;

    private double startTime;
    public HashMap<Sensors.SensorType, Object> values;

    public static robotHardware getInstance() {
        if (instance == null) {
            instance = new robotHardware();
        }
        instance.enabled = true;
        return instance;
    }


    // TODO: FINISH THE PERiODIC SUPPLIER CODE FOR CURRENT SENSORS AND CONTROL HUB BaTTERY WITH PHOTONCORE FIX THE ERROR
    public void init(final HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        this.values = new HashMap<>();

        //battery = hardwareMap.getAll(PhotonLynxVoltageSensor.class).iterator().next();
        battery = hardwareMap.voltageSensor.get("Control Hub");
//        USLeft = new AnalogDistanceSensor(hardwareMap.get(AnalogInput.class, "USLeft"));
//        USRight = new AnalogDistanceSensor(hardwareMap.get(AnalogInput.class, "USRight"));
//        USFront = new AnalogDistanceSensor(hardwareMap.get(AnalogInput.class, "USBack"));
        linkPot = new Potentiometer(hardwareMap.get(AnalogInput.class,"linkPot"));

        leftLimit = new LimitSwitch(hardwareMap.get(DigitalChannel.class, "slideCloseLeft"));
        rightLimit = new LimitSwitch(hardwareMap.get(DigitalChannel.class, "slideCloseRight"));

//        leftColorSensor = hardwareMap.get(RevColorSensorV3.class, "CSLeft");
//        rightColorSensor = hardwareMap.get(RevColorSensorV3.class, "CSRight");

        leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        leftRear = hardwareMap.get(DcMotorEx.class, "leftBack");
        rightRear = hardwareMap.get(DcMotorEx.class, "rightBack");
        rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        leftSlideMotor = hardwareMap.get(DcMotorEx.class, "slideLeft");
        rightSlideMotor = hardwareMap.get(DcMotorEx.class, "slideRight");
        linkageMotor = hardwareMap.get(DcMotorEx.class, "linkageMotor");

        roll = new JServo(hardwareMap.get(Servo.class, "wristServo"));
        pivot = new JServo(hardwareMap.get(Servo.class, "pivotServo"));
        pitch = new JServo(hardwareMap.get(Servo.class, "pitchServo"));
        grabber = new JServo(hardwareMap.get(Servo.class,"grabServo"));

        hangLeft = new JServo(hardwareMap.get(Servo.class, "hangLeft"));
        hangRight = new JServo(hardwareMap.get(Servo.class,"hangRight"));
        // TODO: reverse MOTOR directions if needed
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftRear.setDirection(DcMotorSimple.Direction.REVERSE);
        linkageMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        leftSlideMotor.setDirection(DcMotorSimple.Direction.REVERSE);


        par0 = new OverflowEncoder(new RawEncoder(hardwareMap.get(DcMotorEx.class, "rightBack")));
        par1 = new OverflowEncoder(new RawEncoder(hardwareMap.get(DcMotorEx.class, "leftFront")));
        perp = new OverflowEncoder(new RawEncoder(hardwareMap.get(DcMotorEx.class, "rightFront")));

        // TODO: reverse encoder directions if needed
        par0.setDirection(DcMotorEx.Direction.REVERSE);
        par1.setDirection(DcMotorSimple.Direction.REVERSE);
//        perp.setDirection(DcMotorSimple.Direction.REVERSE);
 
//        localizer = new FusionLocalizer();
        poseUpdater = new PoseUpdater(hardwareMap);


        driveMotors = Arrays.asList(leftFront, leftRear, rightFront, rightRear);
        // TODO: set motor modes
        for (DcMotorEx motor : driveMotors) {
            MotorConfigurationType motorConfigurationType = motor.getMotorType().clone();
            motorConfigurationType.setAchieveableMaxRPMFraction(1.0);
            motor.setMotorType(motorConfigurationType);
        }

        for (DcMotorEx motor : driveMotors) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }


        lift = new JActuator(() -> leftSlideMotor.getCurrentPosition(), () -> boolSubscriber(Sensors.SensorType.SLIDE_LIMIT),leftSlideMotor, rightSlideMotor);
        lift.setPIDController(robotConstants.slideControllerDown); //new PIDController(0.02, 0, 0.000475)
        lift.setFeedforward(JActuator.FeedforwardMode.CONSTANT, robotConstants.slideFFDown);
        lift.setErrorTolerance(5);

        linkage = new JActuator(() -> doubleSubscriber(Sensors.SensorType.LINKAGE_POTENTIO), linkageMotor);
        linkage.setPIDController(robotConstants.linkageController);
        linkage.setTargetPosition(robotConstants.linkageUp);
        linkage.setFeedforward(JActuator.FeedforwardMode.ANGLE_BASED, robotConstants.linkageFF);
        linkage.setErrorTolerance(Math.toRadians(4));

        roll.setAngularRange(0,Math.toRadians(0),1,Math.toRadians(320));
        pitch.setAngularRange(0,Math.toRadians(-140),1,Math.toRadians(90));
        pivot.setAngularRange(0,Math.toRadians(-114),1,Math.toRadians(99));


        armSub = new armSubsystem();
        linkageSub = new linkageSubsystem();
        follower = new followerSubsystem();
        hangSub = new hangSubsystem();
//        neevPathing = new neevsPathingSubsystem(false);



//        follower.holdPoint(new BezierPoint(new Point(0, 0, 1)), 0);


//        values.put(Sensors.SensorType.SLIDE_ENCODER, (leftSlideMotor.getCurrentPosition()));
        values.put(Sensors.SensorType.SLIDE_LIMIT, (leftLimit.isPressed() || rightLimit.isPressed()));
        values.put(Sensors.SensorType.POD_PAR0, par0.getPositionAndVelocity());
        values.put(Sensors.SensorType.POD_PAR1, par1.getPositionAndVelocity());
        values.put(Sensors.SensorType.POD_PERP, perp.getPositionAndVelocity());
        values.put(Sensors.SensorType.LINKAGE_POTENTIO, linkPot.getAngle());

        // non bulk read
//        values.put(Sensors.SensorType.BATTERY, battery.getCachedVoltage());


        values.put(Sensors.SensorType.BATTERY, battery.getVoltage());
        modules = hardwareMap.getAll(LynxModule.class);
        for (LynxModule m : modules) {
            m.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            if (m.isParent() && LynxConstants.isEmbeddedSerialNumber(m.getSerialNumber())) CONTROL_HUB = m;
        }

        hangSub.reset();
        if (IntoTheDeepConstants.IS_AUTO) {
            leftSlideMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            rightSlideMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            leftSlideMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            rightSlideMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

            // TODO: Add start camera here
            synchronized (imuLock) {
                imu = hardwareMap.get(IMU.class, "imu");

                IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.RIGHT, RevHubOrientationOnRobot.UsbFacingDirection.UP));
                imu.initialize(parameters);
            }

            imuOffset = AngleUnit.normalizeRadians(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));


            for (DcMotorEx motor : driveMotors) {
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
//            pitch.setAngle(robotConstants.transferPitch);
//            pivot.setAngle(robotConstants.pivotTransferAngle);
        }
        else {
//            pitch.setAngle(robotConstants.waitPitch);
//            pivot.setAngle(robotConstants.pivotWaitAngle);
        }
//        roll.setAngle(0);

    }

    public void periodic(){
        poseUpdater.periodic();
        follower.periodic();
        armSub.periodic();
        linkageSub.periodic();
        hangSub.periodic();
//        neevPathing.periodic();
    }
    public void write() {
        follower.write();
        armSub.write();
        linkageSub.write();
        hangSub.write();
//        neevPathing.write();
    }
    public void read() {
//        values.put(Sensors.SensorType.SLIDE_ENCODER, leftSlideMotor.getCurrentPosition());
        values.put(Sensors.SensorType.SLIDE_LIMIT, (leftLimit.isPressed() || rightLimit.isPressed()));
        values.put(Sensors.SensorType.POD_PAR0, par0.getPositionAndVelocity());
        values.put(Sensors.SensorType.POD_PAR1, par1.getPositionAndVelocity());
        values.put(Sensors.SensorType.POD_PERP, perp.getPositionAndVelocity());
        values.put(Sensors.SensorType.LINKAGE_POTENTIO, linkPot.getAngle());

        // non bulk read
//        values.put(Sensors.SensorType.BATTERY, battery.getCachedVoltage());
//
        values.put(Sensors.SensorType.BATTERY, battery.getVoltage());

        linkageSub.read();
        armSub.read();
        follower.read();
        hangSub.read();
//        neevPathing.read();
    }

    public void startIMUThread(LinearOpMode opMode) {
        imuThread = new Thread(() -> {
            while (!opMode.isStopRequested()) {
                synchronized (imuLock) {
                    imuAngle = AngleUnit.normalizeRadians(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));
                }
            }
        });
        imuThread.start();
    }
    public void readIMU() {
        imuAngle = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    public double getAngle() {
        return imuAngle - imuOffset + startOffset;
    }

    public void setDrivetrainPowers(double[] powers){
        for (int i = 0; i < driveMotors.size(); i++) {
            driveMotors.get(i).setPower(powers[i]);
        }
    }
    public double doubleSubscriber(Sensors.SensorType topic) {
        Object value = values.getOrDefault(topic, 0.0);
        if (value instanceof Integer) {
            return ((Integer) value).doubleValue();
        } else if (value instanceof Double) {
            return (Double) value;
        } else {
            throw new ClassCastException();
        }
    }

    public int intSubscriber(Sensors.SensorType topic) {
        Object value = values.getOrDefault(topic, 0);
        if (value instanceof Integer) {
            return (Integer) value;
        } else if (value instanceof Double) {
            return ((Double) value).intValue();
        } else {
            throw new ClassCastException();
        }
    }
    public PositionVelocityPair encoderSubscriber(Sensors.SensorType topic) {
        Object value = values.getOrDefault(topic, 0);
        if (value instanceof PositionVelocityPair) {
            return (PositionVelocityPair) value;
        } else {
            throw new ClassCastException();
        }
    }

    public boolean boolSubscriber(Sensors.SensorType topic) {
        return (boolean) values.getOrDefault(topic, 0);
    }
    public List<AprilTagDetection> getAprilTagDetections() {
        if (aprilTag != null && localizer != null) return aprilTag.getDetections();
        return null;
    }
    public void startTimer(){
        startTime = System.nanoTime();
    }
    public double getTimeSec(){
        return ((System.nanoTime()-startTime)/1000000000);
    }
    public double getTimeMs(){
        return ((System.nanoTime()-startTime)/1000000);
    }


}