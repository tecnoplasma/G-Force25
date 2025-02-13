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
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToPickPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToWaitPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToWallpickPosition;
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
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.BezierCurve;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.Point;
import org.firstinspires.ftc.teamcode.common.robot.robotConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

import java.util.function.BooleanSupplier;

@Autonomous
public class autoSpecimenNew extends CommandOpMode {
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
    private Path toSpecimenTwo;
    private Path toSpecimenThree;
    private Path toSpecimenFour;
    private Path toStrafeRearrange;
    private BooleanSupplier busy = () -> !robot.follower.isBusy();
    private BooleanSupplier pastDropX = () -> robot.follower.getPose().getX()>49;
    private BooleanSupplier pastHumanX = () -> robot.follower.getPose().getX()<7.5;
    public float looptime, previousTime, currentTime;

    public void initialize(){
        toDropZoneOne= new Path(new BezierCurve(
                new Point(0,0,Point.CARTESIAN),
                new Point(17,5,Point.CARTESIAN),
                new Point(31.5,17.5,Point.CARTESIAN)// Pre load drop
        )
        );
        toDropZoneOne.setConstantHeadingInterpolation(Math.toRadians(0));

        toSampleOne= new Path(new BezierCurve(
                new Point(31.5,17.5,Point.CARTESIAN),
                new Point(14,0,Point.CARTESIAN),
                new Point(19.25,-14,Point.CARTESIAN)
        )
        );
        toSampleOne.setConstantHeadingInterpolation(5.4294);

        toHumanOne= new Path(new BezierLine(
                new Point(19.25,-14,Point.CARTESIAN),
                new Point(14.5,-21,Point.CARTESIAN)
        )
        );
        toHumanOne.setConstantHeadingInterpolation(3.9288);

        toSampleTwo= new Path(new BezierLine(
                new Point(14.5,-21,Point.CARTESIAN),
                new Point(21,-26.1,Point.CARTESIAN)
        )
        );
        toSampleTwo.setConstantHeadingInterpolation(5.4386);

        toHumanTwo= new Path(new BezierLine(
                new Point(21,-26.1,Point.CARTESIAN),
                new Point(14.5,-21,Point.CARTESIAN)
        )
        );
        toHumanTwo.setConstantHeadingInterpolation(3.9288);

        toSampleThree= new Path(new BezierLine(
                new Point(14.5,-15,Point.CARTESIAN),
                new Point(20.4,-33.7,Point.CARTESIAN)
        )
        );
        toSampleThree.setConstantHeadingInterpolation(5.4416);

        toHumanThree= new Path(new BezierLine(
                new Point(20.4,-33.7,Point.CARTESIAN),
                new Point(13,-25,Point.CARTESIAN)
        )
        );
        toHumanThree.setConstantHeadingInterpolation(Math.toRadians(257));

//        toHumanPick= new Path(new BezierLine(
//                new Point(14.5,-21,Point.CARTESIAN),
////                new Point(7,-47.5,Point.CARTESIAN),
//                new Point(6,-21,Point.CARTESIAN)
//        )
//        );
//        toHumanPick.setConstantHeadingInterpolation(Math.toRadians(0));
        toSpecimenTwo= new Path(new BezierLine(
                new Point(14.5,-21,Point.CARTESIAN),
//                new Point(7,-47.5,Point.CARTESIAN),
                new Point(6.1,-21,Point.CARTESIAN)
        )
        );
        toSpecimenTwo.setConstantHeadingInterpolation(Math.toRadians(0));

        toDropZoneTwo= new Path(new BezierLine(

                new Point(6.1,-21,Point.CARTESIAN),
                new Point(32.9,15,Point.CARTESIAN)
        )
        );
        toDropZoneTwo.setConstantHeadingInterpolation(0);


        toSpecimenThree= new Path(new BezierLine(
                new Point(32.9,15,Point.CARTESIAN),
                new Point(5.6,-20.5,Point.CARTESIAN)
        )
        );
        toSpecimenThree.setConstantHeadingInterpolation(Math.toRadians(0));

        toDropZoneThree= new Path(new BezierLine(
                new Point(5.6,-20.5,Point.CARTESIAN),
                new Point(33.2,13.5,Point.CARTESIAN)
        )                                             );
        toDropZoneThree.setConstantHeadingInterpolation(0);



        toSpecimenFour= new Path(new BezierLine(
                new Point(33.2,13.5,Point.CARTESIAN),
                new Point(5.4,-20.2,Point.CARTESIAN)
        )
        );
        toSpecimenFour.setConstantHeadingInterpolation(Math.toRadians(0));


        toDropZoneFour= new Path(new BezierLine(
                new Point(5.4,-20.2,Point.CARTESIAN),
//                new Point(14,15,Point.CARTESIAN),
                new Point(33.5,11.5,Point.CARTESIAN)
        )
        );
        toDropZoneFour.setConstantHeadingInterpolation(0);

        toStrafeRearrange= new Path(new BezierLine(
                new Point(32.5,11.5,Point.CARTESIAN),
                new Point(32.5,17,Point.CARTESIAN)
        )
        );
        toStrafeRearrange.setConstantHeadingInterpolation(0);


        toHumanPickFromDrop= new Path(new BezierLine(
                new Point(32.5,12,Point.CARTESIAN),
                new Point(6.3,-21,Point.CARTESIAN)
        )
        );
        toHumanPickFromDrop.setConstantHeadingInterpolation(Math.toRadians(0));
        toDropZoneFive= new Path(new BezierLine(
                new Point(6.1,-21,Point.CARTESIAN),
                new Point(32.5,12,Point.CARTESIAN)
        )
        );
        toDropZoneFive.setConstantHeadingInterpolation(0);

        CommandScheduler.getInstance().reset();
        IntoTheDeepConstants.IS_AUTO = true;
        robot.init(hardwareMap);
        robot.follower.setAuto(IntoTheDeepConstants.IS_AUTO);

        CommandScheduler.getInstance().schedule(
                new SequentialCommandGroup(
                        new followPath(toDropZoneOne),
                        new pitchToWaitPosition(),
                        new pivotToDropPosition(),
                        new WaitUntilCommand(busy),
                        new interruptFollower(),
                        new slideToPosition(robotConstants.slideRowSpecimenTicks),
                        new WaitCommand(400),
                        new pitchToDropPosition(),
                        new WaitCommand(200),
                        new releaseCmd(),
                        new WaitCommand(200),
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),
                        new slideToShut(),
                        new WaitCommand(25),

                        new followPath(toSampleOne),
                        new linkageDown(),
                        new WaitUntilCommand(busy),
                        new releaseCmd(),
                        new pivotToHoldPosition(),
                        new pitchToHoldPosition(),
                        new WaitCommand(150),
                        new slideToPosition(1220), //unique for sample 1
                        new setRollAngle(Math.toRadians(30)), //unique for sample 1
                        new WaitCommand(500),
                        new pivotToPickPosition(),
                        new pitchToPickPosition(),
                        new WaitCommand(100),
                        new grabCmd(),
                        new WaitCommand(100),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new slideToPosition(900),

                        new followPath(toHumanOne),
                        new WaitCommand(700),
                        new releaseCmd(),
                        new WaitCommand(100),


                        new followPath(toSampleTwo),
                        new WaitUntilCommand(busy),
                        new linkageDown(),
                        new releaseCmd(),
                        new pivotToHoldPosition(),
                        new pitchToHoldPosition(),
                        new WaitCommand(150),
                        new slideToPosition(900), //unique for sample 2
                        new setRollAngle(Math.toRadians(30)), //unique for sample 2
                        new WaitCommand(40),
                        new pivotToPickPosition(),
                        new pitchToPickPosition(),
                        new WaitCommand(100),
                        new grabCmd(),
                        new WaitCommand(100),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new slideToPosition(900),

                        new followPath(toHumanTwo),
                        new WaitCommand(700),
                        new releaseCmd(),
                        new WaitCommand(100),

                        new linkageUp(),

                        new followPath(toSpecimenTwo),
                        new WaitCommand(200),
                        new pitchToWallpickPosition(),
                        new pivotToWallpickPosition(),
                        new WaitUntilCommand(busy),
                        new WaitCommand(250),
//                            new WaitCommand(500),
                        new grabCmd(),
                        new WaitCommand(70),
                        new pitchToWaitPosition(),
                        new pivotToDropPosition(),

                        new followPath(toDropZoneTwo),
                        new pitchToWaitPosition(),
                        new pivotToDropPosition(),
                        new WaitUntilCommand(busy),
                        new interruptFollower(),
                        new slideToPosition(robotConstants.slideRowSpecimenTicks),
                        new WaitCommand(400),
                        new pitchToDropPosition(),
                        new WaitCommand(200),
                        new releaseCmd(),
                        new WaitCommand(200),
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),
                        new slideToShut(),
                        new WaitCommand(25),

                        new followPath(toSpecimenThree),
                        new WaitCommand(200),
                        new pitchToWallpickPosition(),
                        new pivotToWallpickPosition(),
                        new WaitUntilCommand(busy),
                        new WaitCommand(250),
//                            new WaitCommand(500),
                        new grabCmd(),
                        new WaitCommand(70),
                        new pitchToWaitPosition(),
                        new pivotToDropPosition(),

                        new followPath(toDropZoneThree),
                        new pitchToWaitPosition(),
                        new pivotToDropPosition(),
                        new WaitUntilCommand(busy),
                        new interruptFollower(),
                        new slideToPosition(robotConstants.slideRowSpecimenTicks),
                        new WaitCommand(400),
                        new pitchToDropPosition(),
                        new WaitCommand(200),
                        new interruptFollower(),
                        new releaseCmd(),
                        new WaitCommand(200),
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),
                        new slideToShut(),
                        new WaitCommand(25),

                        new followPath(toSpecimenFour),
                        new WaitCommand(200),
                        new pitchToWallpickPosition(),
                        new pivotToWallpickPosition(),
                        new WaitUntilCommand(busy),
                        new WaitCommand(250),
                        new grabCmd(),
                        new WaitCommand(70),
                        new pitchToWaitPosition(),
                        new pivotToDropPosition(),

                        new followPath(toDropZoneFour),
                        new pitchToWaitPosition(),
                        new pivotToDropPosition(),
                        new WaitUntilCommand(busy),
                        new interruptFollower(),
                        new slideToPosition(robotConstants.slideRowSpecimenTicks),
                        new WaitCommand(400),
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
                        new WaitCommand(500),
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
                        new WaitCommand(400),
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