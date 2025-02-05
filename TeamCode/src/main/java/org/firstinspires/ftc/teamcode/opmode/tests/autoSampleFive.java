package org.firstinspires.ftc.teamcode.opmode.tests;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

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
import org.firstinspires.ftc.teamcode.common.commands.interruptFollower;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.linkageDown;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.linkageRungTouch;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.linkageUp;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.slideToPosition;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.BezierCurve;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.Point;
import org.firstinspires.ftc.teamcode.common.robot.robotConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

import java.util.function.BooleanSupplier;

@Disabled
@Autonomous
public class autoSampleFive extends CommandOpMode {
    private final robotHardware robot = robotHardware.getInstance();
    private Path toDropZone;
    private Path toDropZoneFromZero, toDropZoneFromOne, toDropZoneFromTwo, toDropZoneFromThree;
    private Path toSampleZero;
    private Path toSampleOne;
    private Path toSampleTwo;
    private Path toSampleThree;
    private Path toPark;

    private BooleanSupplier busy = () -> !robot.follower.isBusy();
    private BooleanSupplier linkageReached = () -> robot.linkageSub.hasLinkReached();

//    private BooleanSupplier pastDropX = () -> robot.follower.getPose().getX()>49;
//    private BooleanSupplier pastHumanX = () -> robot.follower.getPose().getX()<7.5;
    public float looptime, previousTime, currentTime;

    public void initialize(){
        toDropZone= new Path(new BezierCurve(
                new Point(0,0,Point.CARTESIAN),
                new Point(16,23.3,Point.CARTESIAN),
                new Point(6.1,41.5,Point.CARTESIAN)
        )
        );
        toDropZone.setLinearHeadingInterpolation(0,5.5041); //in radians

        toSampleZero= new Path(new BezierLine(
                new Point(6.1,41.5,Point.CARTESIAN),
                new Point(2,-31.8,Point.CARTESIAN)
        )
        );
        toSampleZero.setConstantHeadingInterpolation(Math.toRadians(270));

        toDropZoneFromZero= new Path(new BezierCurve(
                new Point(2,-31.3,Point.CARTESIAN),
                new Point(6.1,4,Point.CARTESIAN),
                new Point(6.1,41.5,Point.CARTESIAN)
        )
        );
        toDropZoneFromZero.setLinearHeadingInterpolation(Math.toRadians(270),5.5041); //in radians

        toSampleOne= new Path(new BezierLine(
                new Point(6.1,41.5,Point.CARTESIAN),
                new Point(15.3,24,Point.CARTESIAN)
        )
        );
        toSampleOne.setConstantHeadingInterpolation(0.4125);

        toDropZoneFromOne= new Path(new BezierLine(
                new Point(15.3,24,Point.CARTESIAN),
                new Point(6.1,41.5,Point.CARTESIAN)
        )
        );
        toDropZoneFromOne.setConstantHeadingInterpolation(5.5041);

        toSampleTwo= new Path(new BezierLine(
                new Point(6.1,41.5,Point.CARTESIAN),
                new Point(19.1,30.7,Point.CARTESIAN)
        )
        );
        toSampleTwo.setConstantHeadingInterpolation(0.6454);

        toDropZoneFromTwo= new Path(new BezierLine(
                new Point(19.1,30.7,Point.CARTESIAN),
                new Point(6.1,41.5,Point.CARTESIAN)
        )
        );
        toDropZoneFromTwo.setConstantHeadingInterpolation(5.5041);

        toSampleThree= new Path(new BezierLine(
                new Point(6.1,41.5,Point.CARTESIAN),
                new Point(20.5,37.5,Point.CARTESIAN)
        )
        );
        toSampleThree.setConstantHeadingInterpolation(0.768);

        toDropZoneFromThree= new Path(new BezierLine(
                new Point(20.5,37.5,Point.CARTESIAN),
                new Point(6.1,41.5,Point.CARTESIAN)
        )
        );
        toDropZoneFromThree.setConstantHeadingInterpolation(5.5041);

        toPark= new Path(new BezierCurve(
                new Point(6.1,41.5,Point.CARTESIAN),
                new Point(40,42,Point.CARTESIAN),
                new Point(60,9,Point.CARTESIAN)
        )
        );
        toPark.setConstantHeadingInterpolation(Math.toRadians(270));

        CommandScheduler.getInstance().reset();
        IntoTheDeepConstants.IS_AUTO = true;
//        IntoTheDeepConstants.ALLIANCE = Location.RED;
        robot.init(hardwareMap);
        robot.follower.setAuto(IntoTheDeepConstants.IS_AUTO);

//        while (opModeInInit()) {
//            CommandScheduler.getInstance().reset();

        CommandScheduler.getInstance().schedule(
                new SequentialCommandGroup(
                        new followPath(toDropZone),
                        new grabCmd(),
                        new WaitCommand(750),
                        new slideToPosition(robotConstants.slideRowMax),
                        new WaitUntilCommand(busy),
                        new interruptFollower(),
                        new setRollAngle(0),
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),

                        new WaitCommand(500),

                        new pitchToChuckPosition(),
                        new pivotToChuckPosition(),
                        new WaitCommand(70),
                        new releaseCmd(),
                        new WaitCommand(50),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new slideToPosition(0),

                        new followPath(toSampleZero),
                        new linkageDown(),
                        new releaseCmd(),
                        new pivotToHoldPosition(),
                        new pitchToHoldPosition(),
                        new WaitUntilCommand(busy),
                        new WaitCommand(300),
                        new slideToPosition(robotConstants.slideRowMaxHorizontal), //unique for sample 0
                        new setRollAngle(Math.toRadians(0)), //unique for sample 0
                        new WaitCommand(200),
                        new pivotToPickPosition(),
                        new pitchToPickPosition(),
                        new WaitCommand(175),
                        new grabCmd(),
                        new WaitCommand(20),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new linkageUp(),

                        new followPath(toDropZoneFromZero),
                        new grabCmd(),
                        new WaitUntilCommand(busy),
                        new WaitCommand(300),
                        new slideToPosition(robotConstants.slideRowMax),
                        new interruptFollower(),
                        new setRollAngle(0),
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),
                        new WaitCommand(1000),
                        new pitchToChuckPosition(),
                        new pivotToChuckPosition(),
                        new WaitCommand(70),
                        new releaseCmd(),
                        new WaitCommand(50),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new slideToPosition(0),

                        new followPath(toSampleOne),
                        new linkageDown(),
                        new releaseCmd(),
                        new pivotToHoldPosition(),
                        new pitchToHoldPosition(),
                        new WaitUntilCommand(busy),
                        new WaitCommand(300),
                        new slideToPosition(995), //unique for sample 1
                        new setRollAngle(Math.toRadians(135)), //unique for sample 1
                        new WaitCommand(200),
                        new pivotToPickPosition(),
                        new pitchToPickPosition(),
                        new WaitCommand(175),
                        new grabCmd(),
                        new WaitCommand(20),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new linkageUp(),

                        new followPath(toDropZoneFromOne),
                        new grabCmd(),
                        new WaitUntilCommand(busy),
                        new WaitCommand(300),
                        new slideToPosition(robotConstants.slideRowMax),
                        new interruptFollower(),
                        new setRollAngle(0),
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),
                        new WaitCommand(1000),
                        new pitchToChuckPosition(),
                        new pivotToChuckPosition(),
                        new WaitCommand(70),
                        new releaseCmd(),
                        new WaitCommand(50),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new slideToPosition(0),

                        new followPath(toSampleTwo),
                        new linkageDown(),
                        new releaseCmd(),
                        new pivotToHoldPosition(),
                        new pitchToHoldPosition(),
                        new WaitUntilCommand(busy),
                        new WaitCommand(300),
                        new slideToPosition(870), //unique for sample 2
                        new setRollAngle(Math.toRadians(135)),//unique for sample 1 (havent changed)
                        new WaitCommand(200),
                        new pivotToPickPosition(),
                        new pitchToPickPosition(),
                        new WaitCommand(175),
                        new grabCmd(),
                        new WaitCommand(20),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new linkageUp(),

                        new followPath(toDropZoneFromTwo),
                        new grabCmd(),
                        new WaitUntilCommand(busy),
                        new WaitCommand(300),
                        new slideToPosition(robotConstants.slideRowMax),
                        new interruptFollower(),
                        new setRollAngle(0),
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),
                        new WaitCommand(1000),
                        new pitchToChuckPosition(),
                        new pivotToChuckPosition(),
                        new WaitCommand(70),
                        new releaseCmd(),
                        new WaitCommand(50),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new slideToPosition(0),

                        new followPath(toSampleThree),
                        new linkageDown(),
                        new releaseCmd(),
                        new pivotToHoldPosition(),
                        new pitchToHoldPosition(),
                        new WaitUntilCommand(busy),
                        new WaitCommand(300),
                        new slideToPosition(960), //unique for sample 3
                        new setRollAngle(Math.toRadians(135)),//unique for sample 1 (havent changed)
                        new WaitCommand(600),
                        new pivotToPickPosition(),
                        new pitchToPickPosition(),
                        new WaitCommand(175),
                        new grabCmd(),
                        new WaitCommand(20),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new linkageUp(),

                        new followPath(toDropZoneFromThree),
                        new grabCmd(),
                        new WaitUntilCommand(busy),
                        new WaitCommand(300),
                        new slideToPosition(robotConstants.slideRowMax),
                        new interruptFollower(),
                        new setRollAngle(0),
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),
                        new WaitCommand(1000),
                        new pitchToChuckPosition(),
                        new pivotToChuckPosition(),
                        new WaitCommand(70),
                        new releaseCmd(),
                        new WaitCommand(50),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new slideToPosition(0),

                        new followPath(toPark),
                        new linkageRungTouch()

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
//        telemetry.addData("is it busy", busy.getAsBoolean());
        telemetry.update();
    }
}
