package org.firstinspires.ftc.teamcode.opmode;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.common.IntoTheDeepConstants;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToChuckPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToDaysbeforedropPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToDropPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToHoldPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToPickPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToWaitPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToWallpickPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToChuckPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToDaysbeforedropPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToDropPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToHoldPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToPickPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToWaitPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToWallpickPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.setRollAngle;
import org.firstinspires.ftc.teamcode.common.commands.followPath;
import org.firstinspires.ftc.teamcode.common.commands.grabberCommands.grabCmd;
import org.firstinspires.ftc.teamcode.common.commands.grabberCommands.releaseCmd;
import org.firstinspires.ftc.teamcode.common.commands.interruptFollower;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.linkageDown;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.linkageUp;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.slideToPosition;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.slideToShut;
import org.firstinspires.ftc.teamcode.common.commands.setTargetPose;
import org.firstinspires.ftc.teamcode.common.pathing.localization.Pose;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.common.robot.robotConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

import java.util.function.BooleanSupplier;

@Autonomous
public class autoSpecimenGuptaGlider extends CommandOpMode {
    private final robotHardware robot = robotHardware.getInstance();
    private BooleanSupplier busy = () -> !robot.guptaGlider.isBusy();
    public float looptime, previousTime, currentTime;
    public Pose toDropOne,toDropTwo,toDropThree,toDropFour,toDropFive;
    public Pose toStrafeatDrop;
    public Pose toSpeciArea;
    public Pose beforesampone,toSampleOne;
    public Pose beforehumdropone, toHumDropOne;
    public Pose beforesamptwo,toSampleTwo;
    public Pose beforehumdroptwo, toHumDropTwo;
    public Pose beforesampthree,toSampleThree;
    public Pose beforehumdropthreee, toHumDropThree;
    public Pose beforespectwo,toSpecimenTwo;
    public Pose toSpecimenThree;
    public Pose toSpecimenFour;
    public Pose toSpecimenFive;

    public void initialize(){
        CommandScheduler.getInstance().reset();
        IntoTheDeepConstants.IS_AUTO = true;
        robot.init(hardwareMap);
        robot.guptaGlider.setAuto(IntoTheDeepConstants.IS_AUTO);

        toDropOne = new Pose(32.2,17.5,0);
        toDropTwo = new Pose(32.9,15,0);
        toDropThree = new Pose(33.2,13,0);

        toStrafeatDrop = new Pose(33.2,17,0);

        toDropFour = new Pose(33.5,14.5,0);
        toDropFive = new Pose(33.6,11.5,0);

        toSpeciArea = new Pose(20,0,0);

        beforesampone = new Pose(19.25,-14,0);
        toSampleOne = new Pose(19.25,-14,5.4294);

        beforehumdropone = new Pose(14.5,-21,5.4294);
        toHumDropOne = new Pose(14.5,-21,3.9288);

        beforesamptwo = new Pose(21,-26.8,3.9288);
        toSampleTwo = new Pose(21,-26.8,5.4386);

        beforehumdroptwo = new Pose(14.5,-21,5.4386);
        toHumDropTwo = new Pose(14.5,-21,3.9288);

        beforesampthree = new Pose(14.5,-21,5.4416);
        toSampleThree = new Pose(18.4,-33.7,5.4416);

        beforehumdropthreee = new Pose(14.5,-21,5.4416);
        toHumDropThree = new Pose(14.5,-21,3.9288);

        beforespectwo = new Pose(14.5,-21,0);
        toSpecimenTwo = new Pose(6.3,-21,0);

        toSpecimenThree = new Pose(5.3,-20.5,0);

        toSpecimenFour = new Pose(4.8,-19.8,0);

        toSpecimenFive = new Pose(4.5,-19.5,0);

        CommandScheduler.getInstance().schedule(
                new SequentialCommandGroup(
                        new setTargetPose(toDropOne),
                        new pivotToDaysbeforedropPosition(),
                        new pivotToDaysbeforedropPosition(),
                        new slideToPosition(robotConstants.slideRowSpecimenTicks),
                        new WaitUntilCommand(busy),
                        new WaitCommand(400),
                        new pitchToDropPosition(),
                        new pivotToDropPosition(),
                        new WaitCommand(150),
                        new releaseCmd(),
                        new WaitCommand(75),
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),
                        new slideToShut(),
                        new WaitCommand(25),

                        new setTargetPose(toSpeciArea),
                        new WaitUntilCommand(busy),

                        new setTargetPose(beforesampone),
                        new linkageDown(),
                        new WaitUntilCommand(busy),
                        new WaitCommand(200),
                        new setTargetPose(toSampleOne),
                        new slideToPosition(1220), //unique for sample 1
                        new setRollAngle(Math.toRadians(30)), //unique for sample 1
                        new WaitUntilCommand(busy),
                        new releaseCmd(),
                        new pivotToHoldPosition(),
                        new pitchToHoldPosition(),
                        new WaitCommand(500),
                        new pivotToPickPosition(),
                        new pitchToPickPosition(),
                        new WaitCommand(100),
                        new grabCmd(),
                        new WaitCommand(100),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new slideToPosition(400),

                        new setTargetPose(beforehumdropone),
                        new WaitUntilCommand(busy),
                        new setTargetPose(toHumDropOne),
                        new WaitCommand(700),
                        new releaseCmd(),
                        new WaitCommand(100),

                        new setTargetPose(beforesamptwo),
                        new linkageDown(),
                        new WaitUntilCommand(busy),
                        new setTargetPose(toSampleTwo),
                        new slideToPosition(900), //unique for sample 1
                        new setRollAngle(Math.toRadians(45)), //unique for sample 1
                        new WaitUntilCommand(busy),
                        new releaseCmd(),
                        new pivotToHoldPosition(),
                        new pitchToHoldPosition(),
                        new WaitCommand(400),
                        new pivotToPickPosition(),
                        new pitchToPickPosition(),
                        new WaitCommand(100),
                        new grabCmd(),
                        new WaitCommand(100),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new slideToPosition(400),

                        new setTargetPose(beforehumdroptwo),
                        new WaitUntilCommand(busy),
                        new setTargetPose(toHumDropTwo),
                        new WaitCommand(700),
                        new releaseCmd(),
                        new WaitCommand(100),

                        new setTargetPose(beforesampthree),
                        new linkageDown(),
                        new WaitUntilCommand(busy),
                        new setTargetPose(toSampleThree),
                        new slideToPosition(1220), //unique for sample 1
                        new setRollAngle(Math.toRadians(45)), //unique for sample 1
                        new WaitUntilCommand(busy),
                        new releaseCmd(),
                        new pivotToHoldPosition(),
                        new pitchToHoldPosition(),
                        new WaitCommand(400),
                        new pivotToPickPosition(),
                        new pitchToPickPosition(),
                        new WaitCommand(100),
                        new grabCmd(),
                        new WaitCommand(100),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new slideToPosition(900),

                        new setTargetPose(beforehumdropthreee),
                        new WaitUntilCommand(busy),
                        new setTargetPose(toHumDropThree),
                        new WaitCommand(700),
                        new releaseCmd(),
                        new WaitCommand(100),

                        new linkageUp(),
                        new WaitCommand(200),
                        new pitchToWallpickPosition(),
                        new pivotToWallpickPosition(),
                        new setTargetPose(beforespectwo),
                        new WaitUntilCommand(busy),
                        new setTargetPose(toSpecimenTwo),
                        new WaitUntilCommand(busy),
                        new WaitCommand(400),
                        new grabCmd(),
                        new WaitCommand(70),
                        new pitchToDaysbeforedropPosition(),
                        new pivotToDaysbeforedropPosition(),
                        new slideToPosition(robotConstants.slideRowSpecimenTicks),

                        new setTargetPose(toSpeciArea),
                        new WaitUntilCommand(busy),

                        new setTargetPose(toDropTwo),
                        new WaitUntilCommand(busy),
                        new WaitCommand(400),
                        new pitchToDropPosition(),
                        new pivotToDropPosition(),
                        new WaitCommand(150),
                        new releaseCmd(),
                        new WaitCommand(75),
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),
                        new slideToShut(),
                        new WaitCommand(25),

                        new setTargetPose(toSpeciArea),
                        new WaitUntilCommand(busy),

                        new WaitCommand(200),
                        new pitchToWallpickPosition(),
                        new pivotToWallpickPosition(),
                        new setTargetPose(toSpecimenThree),
                        new WaitUntilCommand(busy),
                        new WaitCommand(400),
                        new grabCmd(),
                        new WaitCommand(70),
                        new pitchToDaysbeforedropPosition(),
                        new pivotToDaysbeforedropPosition(),
                        new slideToPosition(robotConstants.slideRowSpecimenTicks),

                        new setTargetPose(toSpeciArea),
                        new WaitUntilCommand(busy),

                        new setTargetPose(toDropThree),
                        new WaitUntilCommand(busy),
                        new WaitCommand(400),
                        new pitchToDropPosition(),
                        new pivotToDropPosition(),
                        new WaitCommand(150),
                        new releaseCmd(),
                        new WaitCommand(75),
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),
                        new slideToShut(),
                        new WaitCommand(25),

                        new setTargetPose(toSpeciArea),
                        new WaitUntilCommand(busy),

                        new WaitCommand(200),
                        new pitchToWallpickPosition(),
                        new pivotToWallpickPosition(),
                        new setTargetPose(toSpecimenFour),
                        new WaitUntilCommand(busy),
                        new WaitCommand(400),
                        new grabCmd(),
                        new WaitCommand(70),
                        new pitchToDaysbeforedropPosition(),
                        new pivotToDaysbeforedropPosition(),
                        new slideToPosition(robotConstants.slideRowSpecimenTicks),

                        new setTargetPose(toSpeciArea),
                        new WaitUntilCommand(busy),

                        new setTargetPose(toDropFour),
                        new WaitUntilCommand(busy),
                        new WaitCommand(400),
                        new pitchToDropPosition(),
                        new pivotToDropPosition(),
                        new WaitCommand(150),
                        new releaseCmd(),
                        new WaitCommand(75),
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),
                        new slideToShut(),
                        new WaitCommand(25),

                        new setTargetPose(toSpeciArea),
                        new WaitUntilCommand(busy),

                        new WaitCommand(200),
                        new pitchToWallpickPosition(),
                        new pivotToWallpickPosition(),
                        new setTargetPose(toSpecimenFive),
                        new WaitUntilCommand(busy),
                        new WaitCommand(400),
                        new grabCmd(),
                        new WaitCommand(70),
                        new pitchToDaysbeforedropPosition(),
                        new pivotToDaysbeforedropPosition(),
                        new slideToPosition(robotConstants.slideRowSpecimenTicks),

                        new setTargetPose(toSpeciArea),
                        new WaitUntilCommand(busy),

                        new setTargetPose(toDropFive),
                        new WaitUntilCommand(busy),
                        new WaitCommand(400),
                        new pitchToDropPosition(),
                        new pivotToDropPosition(),
                        new WaitCommand(150),
                        new releaseCmd(),
                        new WaitCommand(75),
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),
                        new slideToShut(),
                        new WaitCommand(25),

                        new setTargetPose(toSpeciArea),
                        new WaitUntilCommand(busy),

                        new setTargetPose(toSpecimenFour),
                        new WaitCommand(600),
                        new linkageDown()

                        )
        );


        telemetry.addLine("Robot Initialized.");
        telemetry.update();
//        }



    }
    public void run(){
        CommandScheduler.getInstance().run();
        robot.read();
        robot.periodic();
        robot.write();
        currentTime=System.nanoTime();
        looptime = currentTime-previousTime;
        previousTime= currentTime;
        telemetry.addData("looptime",looptime);
        telemetry.update();
    }
}