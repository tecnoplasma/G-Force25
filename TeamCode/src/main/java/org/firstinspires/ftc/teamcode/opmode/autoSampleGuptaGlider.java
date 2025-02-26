package org.firstinspires.ftc.teamcode.opmode;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.common.IntoTheDeepConstants;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToChuckPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToHoldPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToPickPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToWaitPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToChuckPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToHoldPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToPickPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToWaitPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.setRollAngle;
import org.firstinspires.ftc.teamcode.common.commands.followPath;
import org.firstinspires.ftc.teamcode.common.commands.grabberCommands.grabCmd;
import org.firstinspires.ftc.teamcode.common.commands.grabberCommands.releaseCmd;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.linkageDown;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.linkageUp;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.slideToMax;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.slideToPosition;
import org.firstinspires.ftc.teamcode.common.commands.setDontUseFollower;
import org.firstinspires.ftc.teamcode.common.commands.setTargetPose;
import org.firstinspires.ftc.teamcode.common.pathing.localization.Pose;
import org.firstinspires.ftc.teamcode.common.robot.robotConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

import java.util.function.BooleanSupplier;

@Autonomous
public class autoSampleGuptaGlider extends CommandOpMode {
    private final robotHardware robot = robotHardware.getInstance();
    private BooleanSupplier busy = () -> !robot.guptaGlider.isBusy();
    public float looptime, previousTime, currentTime;
    public Pose beforedropone,toDropOne;
    public Pose beforesampone,toSampleOne;
    public Pose beforesamptwo,toSampleTwo;
    public Pose beforesampthree,toSampleThree;

    public void initialize(){
        CommandScheduler.getInstance().reset();
        IntoTheDeepConstants.IS_AUTO = true;
        robot.init(hardwareMap);
        robot.guptaGlider.setAuto(IntoTheDeepConstants.IS_AUTO);
        robot.follower.setAuto(false);
        robot.follower.setDontUseFollower(true);

        beforedropone = new Pose(5.4,42.2,0);
        toDropOne = new Pose(5.6,42,5.5041);

        beforesampone = new Pose(14.5,24.7,5.5041);
        toSampleOne = new Pose(14.5,24.7,0.4125);

        beforesamptwo = new Pose(18,31.3,5.5041);
        toSampleTwo = new Pose(18,31.3,0.6454);

        beforesampthree = new Pose(20,38.4,5.5041);
        toSampleThree = new Pose(20,38.4,0.8);

        CommandScheduler.getInstance().schedule(
                new SequentialCommandGroup(
//                        new setDontUseFollower(true),
                        new setTargetPose(beforedropone),
                        new WaitCommand(500),
                        new slideToPosition(robotConstants.slideRowMax),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new WaitUntilCommand(busy),
//                        new setTargetPose(rotoSampOne),
//                        new WaitUntilCommand(busy),
                        new setTargetPose(toDropOne),
                        new WaitUntilCommand(busy),
//                        new WaitCommand(5000),
//                        new WaitUntilCommand(busy),
                        new pitchToChuckPosition(),
                        new pivotToChuckPosition(),
                        new WaitCommand(70),
                        new releaseCmd(),
                        new WaitCommand(50),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new slideToPosition(0),

                        new setTargetPose(beforesampone),
                        new linkageDown(),
                        new WaitUntilCommand(busy),
                        new setTargetPose(toSampleOne),
                        new slideToPosition(930), //unique for sample 1
                        new setRollAngle(Math.toRadians(150)), //unique for sample 1
                        new WaitUntilCommand(busy),
                        new releaseCmd(),
                        new pivotToHoldPosition(),
                        new pitchToHoldPosition(),
                        new WaitCommand(300),
                        new pivotToPickPosition(),
                        new pitchToPickPosition(),
                        new WaitCommand(100),
                        new grabCmd(),
                        new WaitCommand(100),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new linkageUp(),

                        new setTargetPose(beforedropone),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new WaitUntilCommand(busy),
        //                        new setTargetPose(rotoSampOne),
        //                        new WaitUntilCommand(busy),
                        new setTargetPose(toDropOne),
                        new WaitUntilCommand(busy),
                        new slideToPosition(robotConstants.slideRowMax),
                        new WaitCommand(1000),
        //                        new WaitCommand(5000),
        //                        new WaitUntilCommand(busy),
                        new pitchToChuckPosition(),
                        new pivotToChuckPosition(),
                        new WaitCommand(70),
                        new releaseCmd(),
                        new WaitCommand(50),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new slideToPosition(0),

                        new setTargetPose(beforesamptwo),
                        new linkageDown(),
                        new WaitUntilCommand(busy),
                        new setTargetPose(toSampleTwo),
                        new slideToPosition(840), //unique for sample 1
                        new setRollAngle(Math.toRadians(150)), //unique for sample 1
                        new WaitUntilCommand(busy),
                        new releaseCmd(),
                        new pivotToHoldPosition(),
                        new pitchToHoldPosition(),
                        new WaitCommand(300),
                        new pivotToPickPosition(),
                        new pitchToPickPosition(),
                        new WaitCommand(100),
                        new grabCmd(),
                        new WaitCommand(100),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new linkageUp(),

                        new setTargetPose(beforedropone),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new WaitUntilCommand(busy),
                        //                        new setTargetPose(rotoSampOne),
                        //                        new WaitUntilCommand(busy),
                        new setTargetPose(toDropOne),
                        new WaitUntilCommand(busy),
                        new slideToPosition(robotConstants.slideRowMax),
                        new WaitCommand(1000),
                        //                        new WaitCommand(5000),
                        //                        new WaitUntilCommand(busy),
                        new pitchToChuckPosition(),
                        new pivotToChuckPosition(),
                        new WaitCommand(70),
                        new releaseCmd(),
                        new WaitCommand(50),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new slideToPosition(0),

                        new setTargetPose(beforesampthree),
                        new linkageDown(),
                        new WaitUntilCommand(busy),
                        new setTargetPose(toSampleThree),
                        new slideToPosition(600),
                        new setRollAngle(Math.toRadians(150)), //unique for sample 3
                        new WaitUntilCommand(busy),
                        new slideToPosition(800), //unique for sample 3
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
                        new linkageUp(),

                        new setTargetPose(beforedropone),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new WaitUntilCommand(busy),
                        //                        new setTargetPose(rotoSampOne),
                        //                        new WaitUntilCommand(busy),
                        new setTargetPose(toDropOne),
                        new WaitUntilCommand(busy),
                        new slideToPosition(robotConstants.slideRowMax),
                        new WaitCommand(1000),
                        //                        new WaitCommand(5000),
                        //                        new WaitUntilCommand(busy),
                        new pitchToChuckPosition(),
                        new pivotToChuckPosition(),
                        new WaitCommand(70),
                        new releaseCmd(),
                        new WaitCommand(50),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new slideToPosition(0)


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