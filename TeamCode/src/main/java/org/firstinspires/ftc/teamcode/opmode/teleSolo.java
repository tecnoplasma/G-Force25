package org.firstinspires.ftc.teamcode.opmode;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.common.IntoTheDeepConstants;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.changeRollAngle;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToChuckPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToDropPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToHoldPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToHumanPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToPickPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToWaitPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pitchToWallpickPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToChuckPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToDropPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToHoldPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToHumanPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToPickPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToWaitPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.pivotToWallpickPosition;
import org.firstinspires.ftc.teamcode.common.commands.armCommands.setRollAngle;
import org.firstinspires.ftc.teamcode.common.commands.grabberCommands.grabCmd;
import org.firstinspires.ftc.teamcode.common.commands.grabberCommands.releaseCmd;
import org.firstinspires.ftc.teamcode.common.commands.hangCommands.hangChill;
import org.firstinspires.ftc.teamcode.common.commands.hangCommands.hangDown;
import org.firstinspires.ftc.teamcode.common.commands.hangCommands.hangUp;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.linkageDown;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.linkageUp;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.slideChangePos;
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.slideToPosition;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.MathFunctions;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.Vector;
import org.firstinspires.ftc.teamcode.common.robot.robotConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.subsystem.linkageSubsystem;

import java.util.function.BooleanSupplier;


@TeleOp
public class teleSolo extends CommandOpMode {
    private final robotHardware robot = robotHardware.getInstance();
    private GamepadEx gamepadSpecimen;
    private GamepadEx gamepadSample;
    private Vector driveVector;
    private Vector headingVector;
    public float looptime, previousTime, currentTime;
    public float servoTime=0;
    private BooleanSupplier linkageDown = () -> robot.linkageSub.getLinkageState()== linkageSubsystem.linkageState.down;

    @Override
    public void initialize(){
        CommandScheduler.getInstance().reset();
        IntoTheDeepConstants.IS_AUTO = false;
        gamepadSpecimen = new GamepadEx(gamepad1);
        gamepadSample = new GamepadEx(gamepad2);
        robot.init(hardwareMap);
        robot.follower.setAuto(IntoTheDeepConstants.IS_AUTO);

        gamepadSample.getGamepadButton(GamepadKeys.Button.X).whenPressed(
                new SequentialCommandGroup(
                        new linkageDown(),
                        new slideToPosition(1100),
                        new releaseCmd(),
                        new pivotToHoldPosition(),
                        new pitchToHoldPosition()

                )
        );
        gamepadSpecimen.getGamepadButton(GamepadKeys.Button.X).whenPressed(
                new SequentialCommandGroup(
                        new linkageDown(),
                        new releaseCmd(),
                        new pivotToHoldPosition(),
                        new pitchToHoldPosition()
                )
        );

        gamepadSample.getGamepadButton(GamepadKeys.Button.A).whenPressed(
                new SequentialCommandGroup(
                        new releaseCmd(),
                        new WaitCommand(20),
                        new pivotToPickPosition(),
                        new pitchToPickPosition(),
                        new WaitCommand(175),
                        new grabCmd(),
                        new WaitCommand(20),
                        new pitchToHoldPosition(),
                        new pivotToHoldPosition()
                )
        );
        gamepadSpecimen.getGamepadButton(GamepadKeys.Button.A).whenPressed(
                new ConditionalCommand(
                        new SequentialCommandGroup(
                                new releaseCmd(),
                                new WaitCommand(20),
                                new pivotToPickPosition(),
                                new pitchToPickPosition(),
                                new WaitCommand(175),
                                new grabCmd(),
                                new WaitCommand(20),
                                new pitchToHoldPosition(),
                                new pivotToHoldPosition()
                        ),
                        new SequentialCommandGroup(
                                new grabCmd(),
                                new WaitCommand(200),
                                new slideToPosition(robotConstants.slideRowSpecimenTicks),
                                new WaitCommand(500),
                                new pitchToWaitPosition(),
                                new WaitCommand(200),
                                new pivotToDropPosition()
                        ),
                        linkageDown
                )
        );



        gamepadSample.getGamepadButton(GamepadKeys.Button.Y).whenPressed(
                new SequentialCommandGroup(
                        new setRollAngle(0),
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),
                        new linkageUp(),
                        new slideToPosition(robotConstants.slideRowMax)
                )
        );
        gamepadSpecimen.getGamepadButton(GamepadKeys.Button.Y).whenPressed(
                new SequentialCommandGroup(
                        new setRollAngle(0),
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),
                        new linkageUp(),
                        new slideToPosition(robotConstants.slideRowMax)
                )
        );


        gamepadSample.getGamepadButton(GamepadKeys.Button.B).whenPressed(
                new SequentialCommandGroup(
                        new pitchToChuckPosition(),
                        new pivotToChuckPosition(),
                        new WaitCommand(70),
                        new releaseCmd(),
                        new WaitCommand(50),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new slideToPosition(0),
                        new linkageUp()
                )
        );

        gamepadSample.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whileActiveContinuous(
                new SequentialCommandGroup(
                        new changeRollAngle(Math.toRadians(-7)),
                        new WaitCommand(1)
                )
        );
        gamepadSample.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whileActiveContinuous(
                new SequentialCommandGroup(
                        new changeRollAngle(Math.toRadians(7)),
                        new WaitCommand(1)
                )
        );
        gamepadSpecimen.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whileActiveContinuous(
                new SequentialCommandGroup(
                        new changeRollAngle(Math.toRadians(-7)),
                        new WaitCommand(1)
                )
        );
        gamepadSpecimen.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whileActiveContinuous(
                new SequentialCommandGroup(
                        new changeRollAngle(Math.toRadians(7)),
                        new WaitCommand(1)
                )
        );

        gamepadSpecimen.getGamepadButton(GamepadKeys.Button.X).whenPressed(
                new SequentialCommandGroup(
                        new linkageUp(),
                        new pivotToWallpickPosition(),
                        new pitchToWallpickPosition(),
                        new releaseCmd()
                )
        );
        gamepadSpecimen.getGamepadButton(GamepadKeys.Button.Y).whenPressed(
                new SequentialCommandGroup(
                        new grabCmd(),
                        new WaitCommand(200),
                        new slideToPosition(robotConstants.slideRowSpecimenTicks),
                        new WaitCommand(500),
                        new pitchToWaitPosition(),
                        new WaitCommand(200),
                        new pivotToDropPosition()
                )
        );
        gamepadSpecimen.getGamepadButton(GamepadKeys.Button.A).whenPressed(
                new SequentialCommandGroup(
                        new pitchToDropPosition(),
                        new pivotToDropPosition(),
                        new slideToPosition(robotConstants.slideRowSpecimenTicks+100)
                )
        );
        gamepadSpecimen.getGamepadButton(GamepadKeys.Button.B).whenPressed(
                new SequentialCommandGroup(
                        new pitchToDropPosition(),
                        new WaitCommand(500),
                        new releaseCmd(),
                        new WaitCommand(500),
                        new slideToPosition(0),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition()
                )
        );

        robot.read();
        robot.periodic();
//        robot.write();
        driveVector = new Vector();
        headingVector = new Vector();
        while (opModeInInit()) {
            telemetry.addLine("Robot Initialized.");
            telemetry.update();
        }

    }
    @Override
    public void run(){
        CommandScheduler.getInstance().run();
        robot.read();
        robot.periodic();
        robot.write();

        driveVector.setOrthogonalComponents(gamepadSpecimen.getLeftY() + gamepadSample.getLeftY(), -gamepadSpecimen.getLeftX()-gamepadSample.getLeftX());
        driveVector.setMagnitude(MathFunctions.clamp(driveVector.getMagnitude(), 0, 1));
        driveVector.rotateVector(robot.follower.getPose().getHeading());
        headingVector.setComponents((gamepadSpecimen.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER)-gamepadSpecimen.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER))*0.5 + (gamepadSample.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER)-gamepadSample.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER))*0.5, robot.follower.getPose().getHeading());
        robot.follower.setMovementVectors(robot.follower.getCentripetalForceCorrection(), headingVector, driveVector);

        if (gamepadSample.getGamepadButton(GamepadKeys.Button.DPAD_UP).get() || gamepadSpecimen.getGamepadButton(GamepadKeys.Button.DPAD_UP).get()){
            CommandScheduler.getInstance().schedule(new slideChangePos(45));
        }
        if (gamepadSample.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).get() || gamepadSpecimen.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).get()){
            CommandScheduler.getInstance().schedule(
                    new ConditionalCommand(
                            new slideChangePos(-22),
                            new slideChangePos(-45),
                            linkageDown
                    )
            );
        }
//        if (gamepadSample.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER)>0.5){
//            CommandScheduler.getInstance().schedule(
//                    new SequentialCommandGroup(
//                            new linkageUp(),
//                            new pivotToHumanPosition(),
//                            new pitchToHumanPosition(),
//                            new WaitCommand(600),
//                            new releaseCmd()
//                    )
//            );
//        }
        if (gamepadSample.getGamepadButton(GamepadKeys.Button.LEFT_STICK_BUTTON).get()){
            servoTime=0;
            CommandScheduler.getInstance().schedule(
                    new hangUp()
            );
        }
        else if (gamepadSample.getGamepadButton(GamepadKeys.Button.RIGHT_STICK_BUTTON).get()) {
            servoTime=currentTime;
            CommandScheduler.getInstance().schedule(
                    new hangDown()
            );
        }
        else{
            if (((int)(currentTime/1000000-servoTime/1000000))>5000) //5seconds
                CommandScheduler.getInstance().schedule(
                        new hangChill()
                );
        }



        currentTime=System.nanoTime();
        looptime = currentTime-previousTime;
        previousTime= currentTime;
        telemetry.addData("looptime",looptime);
        telemetry.addData("times",((int)(currentTime/1000000-servoTime/1000000)));
        telemetry.update();

    }
}