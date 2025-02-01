package org.firstinspires.ftc.teamcode.opmode;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.common.IntoTheDeepConstants;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToDropPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToHoldPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToWaitPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToWallpickPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToDropPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToWaitPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToWallpickPosition;
import org.firstinspires.ftc.teamcode.common.commands.followPath;
import org.firstinspires.ftc.teamcode.common.commands.grabberCommands.grabCmd;
import org.firstinspires.ftc.teamcode.common.commands.grabberCommands.releaseCmd;
import org.firstinspires.ftc.teamcode.common.commands.interruptFollower;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.slideToPosition;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.slideToShut;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.BezierCurve;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.Point;
import org.firstinspires.ftc.teamcode.common.robot.Location;
import org.firstinspires.ftc.teamcode.common.robot.robotConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

import java.util.WeakHashMap;
import java.util.function.BooleanSupplier;

@Autonomous
public class autoSpecimen extends CommandOpMode {
    private final robotHardware robot = robotHardware.getInstance();
    private Path toDropZoneOne;
    private Path toDropZoneTwo;
    private Path toDropZoneThree;
    private Path toDropZoneFour;
    private Path toDropZoneFive;
    private Path toSampleOne;
    private Path toSampleTwo;
    private Path toSampleStrafeOne;
    private Path toSampleThree;
    private Path toSampleStrafeTwo;
    private Path toHumanOne;
    private Path toHumanTwo;
    private Path toHumanThree;
    private Path toHumanPick;
    private Path toHumanPickFromDrop;
    private Path toStrafeRearrange;
    private BooleanSupplier busy = () -> !robot.follower.isBusy();
    private BooleanSupplier pastDropX = () -> robot.follower.getPose().getX()>49;
    private BooleanSupplier pastHumanX = () -> robot.follower.getPose().getX()<7.5;
    public float looptime, previousTime, currentTime;

    public void initialize(){
        toDropZoneOne= new Path(new BezierCurve(
                new Point(0,0,Point.CARTESIAN),
                new Point(17,5,Point.CARTESIAN),
                new Point(31.5,18.5,Point.CARTESIAN)
        )
        );
        toDropZoneOne.setConstantHeadingInterpolation(Math.toRadians(0));

        toSampleOne= new Path(new BezierCurve(
                new Point(33,19.6,Point.CARTESIAN),
                new Point(18,-22,Point.CARTESIAN),
                new Point(17,-20,Point.CARTESIAN),
                new Point(20,-20,Point.CARTESIAN),
                new Point(29.6,-20,Point.CARTESIAN),
                new Point(36.8,-20.7,Point.CARTESIAN),
                new Point(49,-20,Point.CARTESIAN),
                new Point(51,-32,Point.CARTESIAN)
        )
        );
        toSampleOne.setLinearHeadingInterpolation(Math.toRadians(0),Math.toRadians(180));

        toHumanOne= new Path(new BezierLine(
                new Point(51,-32,Point.CARTESIAN),
                new Point(7,-32,Point.CARTESIAN)
        )
        );
        toHumanOne.setConstantHeadingInterpolation(Math.toRadians(180));

        toSampleTwo= new Path(new BezierCurve(
                new Point(7,-32,Point.CARTESIAN),
                new Point(50,-32,Point.CARTESIAN),
                new Point(50,-32,Point.CARTESIAN), //siddy boutta be like wo
                new Point(50,-32,Point.CARTESIAN),
                new Point(50,-43,Point.CARTESIAN)
        )
        );
        toSampleTwo.setConstantHeadingInterpolation(Math.toRadians(180));

        toSampleStrafeOne= new Path(new BezierLine(
                new Point(50,-32,Point.CARTESIAN),
                new Point(50,-43,Point.CARTESIAN)
        )
        );
        toSampleStrafeOne.setConstantHeadingInterpolation(Math.toRadians(180));

        toHumanTwo= new Path(new BezierLine(
                new Point(50,-43,Point.CARTESIAN),
                new Point(7,-42,Point.CARTESIAN)
        )
        );
        toHumanTwo.setConstantHeadingInterpolation(Math.toRadians(180));

        toSampleThree= new Path(new BezierCurve(
                new Point(7,-42,Point.CARTESIAN),
                new Point(50,-42,Point.CARTESIAN),
                new Point(50,-42,Point.CARTESIAN), //siddy boutta be like wo
                new Point(50,-42,Point.CARTESIAN),
                new Point(50,-47.5,Point.CARTESIAN)
        )
        );
        toSampleThree.setConstantHeadingInterpolation(Math.toRadians(180));

        toSampleStrafeTwo= new Path(new BezierLine(
                new Point(50,-40,Point.CARTESIAN),
                new Point(50,-48.5,Point.CARTESIAN)
        )
        );
        toSampleStrafeTwo.setConstantHeadingInterpolation(Math.toRadians(180));

        toHumanThree= new Path(new BezierLine(
                new Point(50,-47.5,Point.CARTESIAN),
                new Point(7,-47.5,Point.CARTESIAN)
        )
        );
        toHumanThree.setConstantHeadingInterpolation(Math.toRadians(180));

        toHumanPick= new Path(new BezierLine(
                new Point(7,-47.5,Point.CARTESIAN),
                new Point(5.7,-21,Point.CARTESIAN)
        )
        );
        toHumanPick.setConstantHeadingInterpolation(Math.toRadians(0));

        toDropZoneTwo= new Path(new BezierLine(
                new Point(6,-21,Point.CARTESIAN),
                new Point(31.5,15,Point.CARTESIAN)
        )
        );
        toDropZoneTwo.setConstantHeadingInterpolation(0);

        toHumanPickFromDrop= new Path(new BezierLine(
                new Point(31.5,18.6,Point.CARTESIAN),
                new Point(5.7,-21,Point.CARTESIAN)
        )
        );
        toHumanPickFromDrop.setConstantHeadingInterpolation(Math.toRadians(0));

        toDropZoneThree= new Path(new BezierLine(
                new Point(6,-21,Point.CARTESIAN),
                new Point(31.5,12,Point.CARTESIAN)
        )                                             );
        toDropZoneThree.setConstantHeadingInterpolation(0);

        toStrafeRearrange= new Path(new BezierLine(
                new Point(31.5,12,Point.CARTESIAN),
                new Point(31.4,17,Point.CARTESIAN)
        )
        );
        toStrafeRearrange.setConstantHeadingInterpolation(0);

        toDropZoneFour= new Path(new BezierLine(
                new Point(6.1,-21,Point.CARTESIAN),
                new Point(31.5,15,Point.CARTESIAN)
        )
        );
        toDropZoneFour.setConstantHeadingInterpolation(0);

        toDropZoneFive= new Path(new BezierLine(
                new Point(6.1,-21,Point.CARTESIAN),
                new Point(31.5,12,Point.CARTESIAN)
        )
        );
        toDropZoneFive.setConstantHeadingInterpolation(0);

        CommandScheduler.getInstance().reset();
        IntoTheDeepConstants.IS_AUTO = true;
//        IntoTheDeepConstants.ALLIANCE = Location.RED;
        robot.init(hardwareMap);
        robot.follower.setAuto(IntoTheDeepConstants.IS_AUTO);

//        while (opModeInInit()) {
//            CommandScheduler.getInstance().reset();

            CommandScheduler.getInstance().schedule(
                    new SequentialCommandGroup(
                            new followPath(toDropZoneOne),
                            new pitchToWaitPosition(),
                            new pivotToDropPosition(),
                            new WaitUntilCommand(busy),
                            new interruptFollower(),
                            new slideToPosition(robotConstants.slideRowSpecimenTicks),
                            new WaitCommand(500),
                            new pitchToDropPosition(),
                            new WaitCommand(200),
                            new releaseCmd(),
                            new WaitCommand(200),
                            new pivotToWaitPosition(),
                            new pitchToWaitPosition(),
                            new slideToShut(),
                            new WaitCommand(25),

                            new followPath(toSampleOne),
                            new WaitUntilCommand(pastDropX),

                            new followPath(toHumanOne),
                            new WaitUntilCommand(pastHumanX),

                            new followPath(toSampleTwo),
                            new WaitUntilCommand(pastDropX),

//                            new followPath(toSampleStrafeOne),
//                            new WaitUntilCommand(busy),

                            new followPath(toHumanTwo),
                            new WaitUntilCommand(pastHumanX),

                            new followPath(toSampleThree),
                            new WaitUntilCommand(busy),

//                            new followPath(toSampleStrafeTwo),
//                            new WaitUntilCommand(busy),

                            new followPath(toHumanThree),
                            new WaitUntilCommand(pastHumanX),

                            new releaseCmd(),
                            new followPath(toHumanPick),
                            new WaitCommand(200),
                            new pitchToWallpickPosition(),
                            new pivotToWallpickPosition(),
                            new WaitUntilCommand(busy),
                            new WaitCommand(1500),
                            new grabCmd(),
                            new WaitCommand(100),
                            new pitchToWaitPosition(),
                            new pivotToDropPosition(),

                            new followPath(toDropZoneTwo),
                            new pitchToWaitPosition(),
                            new pivotToDropPosition(),
                            new WaitUntilCommand(busy),
                            new interruptFollower(),
                            new slideToPosition(robotConstants.slideRowSpecimenTicks),
                            new WaitCommand(1000),
                            new pitchToDropPosition(),
                            new WaitCommand(200),
                            new releaseCmd(),
                            new WaitCommand(200),
                            new pivotToWaitPosition(),
                            new pitchToWaitPosition(),
                            new slideToShut(),
                            new WaitCommand(25),

                            new followPath(toHumanPickFromDrop),
                            new WaitCommand(200),
                            new pitchToWallpickPosition(),
                            new pivotToWallpickPosition(),
                            new WaitUntilCommand(busy),
                            new WaitCommand(1500),
                            new grabCmd(),
                            new WaitCommand(100),
                            new pitchToWaitPosition(),
                            new pivotToDropPosition(),

                            new followPath(toDropZoneThree),
                            new pitchToWaitPosition(),
                            new pivotToDropPosition(),
                            new WaitUntilCommand(busy),
                            new interruptFollower(),
                            new slideToPosition(robotConstants.slideRowSpecimenTicks),
                            new WaitCommand(1000),
                            new pitchToDropPosition(),
                            new WaitCommand(200),
                            new slideToPosition(robotConstants.slideRowSpecimenTicks+50),
                            new followPath(toStrafeRearrange),
                            new WaitUntilCommand(busy),
                            new interruptFollower(),
                            new releaseCmd(),
                            new WaitCommand(200),
                            new pivotToWaitPosition(),
                            new pitchToWaitPosition(),
                            new slideToShut(),
                            new WaitCommand(25),

                            new followPath(toHumanPickFromDrop),
                            new WaitCommand(200),
                            new pitchToWallpickPosition(),
                            new pivotToWallpickPosition(),
                            new WaitUntilCommand(busy),
                            new WaitCommand(1500),
                            new grabCmd(),
                            new WaitCommand(100),
                            new pitchToWaitPosition(),
                            new pivotToDropPosition(),

                            new followPath(toDropZoneFour),
                            new pitchToWaitPosition(),
                            new pivotToDropPosition(),
                            new WaitUntilCommand(busy),
                            new interruptFollower(),
                            new slideToPosition(robotConstants.slideRowSpecimenTicks),
                            new WaitCommand(1000),
                            new pitchToDropPosition(),
                            new WaitCommand(200),
                            new releaseCmd(),
                            new WaitCommand(200),
                            new pivotToWaitPosition(),
                            new pitchToWaitPosition(),
                            new slideToShut(),
                            new WaitCommand(25),

                            new followPath(toHumanPickFromDrop),
                            new WaitCommand(200),
                            new pitchToWallpickPosition(),
                            new pivotToWallpickPosition(),
                            new WaitUntilCommand(busy),
                            new WaitCommand(1500),
                            new grabCmd(),
                            new WaitCommand(100),
                            new pitchToWaitPosition(),
                            new pivotToDropPosition(),

                            new followPath(toDropZoneFive),
                            new pitchToWaitPosition(),
                            new pivotToDropPosition(),
                            new WaitUntilCommand(busy),
                            new interruptFollower(),
                            new slideToPosition(robotConstants.slideRowSpecimenTicks),
                            new WaitCommand(1000),
                            new pitchToDropPosition(),
                            new WaitCommand(200),
                            new releaseCmd(),
                            new WaitCommand(200),
                            new pivotToWaitPosition(),
                            new pitchToWaitPosition(),
                            new slideToShut(),
                            new WaitCommand(25),

                            new followPath(toHumanPickFromDrop),
                            new WaitUntilCommand(busy)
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
