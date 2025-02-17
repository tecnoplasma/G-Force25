package org.firstinspires.ftc.teamcode.opmode.tests;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.common.IntoTheDeepConstants;
import org.firstinspires.ftc.teamcode.common.commands.setTargetPose;
import org.firstinspires.ftc.teamcode.common.pathing.localization.Pose;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

@Disabled
@Autonomous
public class guptaGliderTest extends CommandOpMode {
    private final robotHardware robot = robotHardware.getInstance();
    //    private BooleanSupplier pastDropX = () -> robot.follower.getPose().getX()>49;
//    private BooleanSupplier pastHumanX = () -> robot.follower.getPose().getX()<7.5;
    public float looptime, previousTime, currentTime;

    public void initialize(){
        CommandScheduler.getInstance().reset();
        IntoTheDeepConstants.IS_AUTO = true;
        robot.init(hardwareMap);
        robot.guptaGlider.setAuto(IntoTheDeepConstants.IS_AUTO);
//        robot.follower.setAuto(false);

//        while (opModeInInit()) {
//            CommandScheduler.getInstance().reset();

        CommandScheduler.getInstance().schedule(
                new SequentialCommandGroup(
                        new setTargetPose(new Pose(20,20,Math.toRadians(90)))
//                        new WaitCommand(5000),
//                        new setTargetPose(new Pose(0,0,0))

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
        telemetry.addData("targetx", robot.guptaGlider.getTargetPose().getX() + " "+ robot.guptaGlider.getTargetPose().getY()+" "+ robot.guptaGlider.getTargetPose().getHeading());
        telemetry.addData("pathing", robot.guptaGlider.getPose().getX() + " "+ robot.guptaGlider.getPose().getY()+" "+ robot.guptaGlider.getPose().getHeading());
        telemetry.addData("poseupdater", robot.poseUpdater.getPose().getX() + " "+robot.poseUpdater.getPose().getY()+" "+ robot.guptaGlider.getPose().getHeading());
        telemetry.update();
    }
}