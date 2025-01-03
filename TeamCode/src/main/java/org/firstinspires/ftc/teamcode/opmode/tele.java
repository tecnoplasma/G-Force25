package org.firstinspires.ftc.teamcode.opmode;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.common.IntoTheDeepConstants;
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
import org.firstinspires.ftc.teamcode.common.commands.linkageCommands.slideToRow;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.MathFunctions;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.Vector;
import org.firstinspires.ftc.teamcode.common.robot.robotConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.subsystem.armSubsystem;
import org.firstinspires.ftc.teamcode.common.subsystem.linkageSubsystem;

import java.util.function.BooleanSupplier;


@TeleOp
public class tele extends CommandOpMode {
    private final robotHardware robot = robotHardware.getInstance();
    private GamepadEx gamepadDrivetrain;
    private GamepadEx gamepadMechanism;
    private Vector driveVector;
    private Vector headingVector;
    public float looptime, previousTime, currentTime;

    private int targetPos = 1;
    private double[] rollAngles = {0, Math.toRadians(90), Math.toRadians(270)};
    private int rollIndex = 0;
    private BooleanSupplier linkageDown = () -> robot.linkageSub.getLinkageState()== linkageSubsystem.linkageState.down;

    @Override
    public void initialize(){
        CommandScheduler.getInstance().reset();
        IntoTheDeepConstants.IS_AUTO = false;
        gamepadDrivetrain = new GamepadEx(gamepad1);
        gamepadMechanism = new GamepadEx(gamepad2);
        robot.init(hardwareMap);
        robot.follower.setAuto(IntoTheDeepConstants.IS_AUTO);

//        gamepadMechanism.getGamepadButton(GamepadKeys.Button.DPAD_UP).whenActive(
//                new InstantCommand(new Runnable() {
//                @Override
//                public void run() {
//                    targetPos+=10;
//                }
//                })
//
//        );
//        gamepadMechanism.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).whenActive(
//                new InstantCommand(new Runnable() {
//                    @Override
//                    public void run() {
//                                if(targetPos!=0)targetPos-=10;
//                            }
//                })
//
//        );
        gamepadMechanism.getGamepadButton(GamepadKeys.Button.X).whenPressed(
                new SequentialCommandGroup(
                        new linkageDown(),
                        new releaseCmd(),
                        new pivotToHoldPosition(),
                        new pitchToHoldPosition()
                )
        );
        gamepadMechanism.getGamepadButton(GamepadKeys.Button.A).whenPressed(
                new ConditionalCommand(
                        new SequentialCommandGroup(
                                new pivotToPickPosition(),
                                new pitchToPickPosition(),
                                new WaitCommand(300),
                                new grabCmd(),
                                new WaitCommand(300),
                                new pitchToWaitPosition(),
                                new pivotToWaitPosition()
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
        gamepadMechanism.getGamepadButton(GamepadKeys.Button.Y).whenPressed(
                new SequentialCommandGroup(
                        new pivotToWaitPosition(),
                        new pitchToWaitPosition(),
                        new linkageUp(),
                        new slideToPosition(0),
                        new InstantCommand(new Runnable() {
                            @Override
                            public void run() {
                                rollIndex=0;
                            }
                        })
                )
        );
        gamepadMechanism.getGamepadButton(GamepadKeys.Button.B).whenPressed(
                new SequentialCommandGroup(
                        new pitchToChuckPosition(),
                        new pivotToChuckPosition(),
//                        new WaitCommand(50),
                        new releaseCmd(),
                        new WaitCommand(300),
//                        new InstantCommand(new Runnable() {
//                            @Override
//                            public void run() {
//                                targetPos=0;
//                            }
//                        }),
                        new slideToPosition(0),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition(),
                        new linkageUp()
                )
        );
        gamepadMechanism.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenPressed(new InstantCommand(new Runnable() {
            @Override
            public void run() {
                if(rollIndex != 0) rollIndex-=1;
                else rollIndex = 2;
            }
        }));
        gamepadMechanism.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenPressed(new InstantCommand(new Runnable() {
            @Override
            public void run() {
                if(rollIndex != 2) rollIndex+=1;
                else rollIndex = 0;
            }
        }));
        gamepadMechanism.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT).whenPressed(
                new SequentialCommandGroup(
                        new linkageUp(),
                        new pivotToHumanPosition(),
                        new pitchToHumanPosition(),
                        new WaitCommand(600),
                        new releaseCmd()
                )
          );
        gamepadDrivetrain.getGamepadButton(GamepadKeys.Button.X).whenPressed(
                new SequentialCommandGroup(
                        new linkageUp(),
                        new pivotToWallpickPosition(),
                        new pitchToWallpickPosition(),
                        new releaseCmd()
                )
        );
        gamepadDrivetrain.getGamepadButton(GamepadKeys.Button.Y).whenPressed(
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
        gamepadDrivetrain.getGamepadButton(GamepadKeys.Button.A).whenPressed(
                new SequentialCommandGroup(
                        new pitchToDropPosition(),
                        new pivotToDropPosition()
                )
        );
        gamepadDrivetrain.getGamepadButton(GamepadKeys.Button.B).whenPressed(
                new SequentialCommandGroup(
                        new pitchToDropPosition(),
                        new WaitCommand(500),
                        new releaseCmd(),
                        new WaitCommand(500),
//                        new InstantCommand(new Runnable() { @Override
//                        public void run() {
//                            targetPos=0;
//                        }
//                        }),
                        new slideToPosition(0),
                        new pitchToWaitPosition(),
                        new pivotToWaitPosition()
                )
        );
        gamepadMechanism.getGamepadButton(GamepadKeys.Button.LEFT_STICK_BUTTON).whenPressed(
                new hangUp()
        );
//        gamepadMechanism.getGamepadButton(GamepadKeys.Button.LEFT_STICK_BUTTON).whenInactive(
//                new hangChill()
//        );
        gamepadMechanism.getGamepadButton(GamepadKeys.Button.RIGHT_STICK_BUTTON).whenPressed(
                new hangDown()
        );
//        gamepadMechanism.getGamepadButton(GamepadKeys.Button.RIGHT_STICK_BUTTON).whenInactive(
//                new hangChill()
//        );



//        gamepadMechanism.getGamepadButton(GamepadKeys.Button.LEFT_STICK_BUTTON).whenPressed(new SequentialCommandGroup(new slideToRow(0),new linkageUp()));
//        gamepadMechanism.getGamepadButton(GamepadKeys.Button.RIGHT_STICK_BUTTON).whenPressed(new SequentialCommandGroup(new slideToRow(0),new linkageDown()));

        robot.read();
        robot.periodic();
        robot.write();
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


//        driveVector.setOrthogonalComponents(gamepadDrivetrain.getLeftY(), (gamepadDrivetrain.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER)-gamepadDrivetrain.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER))*0.5);
//        driveVector.setMagnitude(MathFunctions.clamp(driveVector.getMagnitude(), 0, 1));
//        driveVector.rotateVector(robot.follower.getPose().getHeading());
//        headingVector.setComponents(gamepadDrivetrain.getRightX(), robot.follower.getPose().getHeading());
//        robot.follower.setMovementVectors(robot.follower.getCentripetalForceCorrection(), headingVector, driveVector);

        driveVector.setOrthogonalComponents(gamepadDrivetrain.getLeftY(), -gamepadDrivetrain.getLeftX());
        driveVector.setMagnitude(MathFunctions.clamp(driveVector.getMagnitude(), 0, 1));
        driveVector.rotateVector(robot.follower.getPose().getHeading());
        headingVector.setComponents((gamepadDrivetrain.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER)-gamepadDrivetrain.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER))*0.5, robot.follower.getPose().getHeading());
        robot.follower.setMovementVectors(robot.follower.getCentripetalForceCorrection(), headingVector, driveVector);



//        if (robot.armSub.getGrabState()== armSubsystem.grabberState.grab && gamepadMechanism.getGamepadButton(GamepadKeys.Button.DPAD_UP).get()){
//            CommandScheduler.getInstance().schedule(new SequentialCommandGroup(
////                    new InstantCommand(new Runnable() {
////                        @Override
////                        public void run() {
////                            targetPos=robotConstants.slideRowMax;
////                        }
////                    }),
//                    new slideToPosition(robotConstants.slideRowMax),
//                    new WaitCommand(1000),
//                    new pivotToDropPosition()
//            ));
//        }
        if ((robot.armSub.getPivotState() == armSubsystem.armState.hold) || (robot.armSub.getPivotState() == armSubsystem.armState.pick) && rollAngles[rollIndex]!=robot.armSub.getRollAngle() && (robot.linkageSub.getLinkageState() == linkageSubsystem.linkageState.up)){
            CommandScheduler.getInstance().schedule(new setRollAngle(rollAngles[rollIndex]));
        }
        if (gamepadMechanism.getGamepadButton(GamepadKeys.Button.DPAD_UP).get()){
            CommandScheduler.getInstance().schedule(new slideChangePos(45));
//            targetPos+=35;
        }
        if (gamepadMechanism.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).get()){
            CommandScheduler.getInstance().schedule(new slideChangePos(-45));
//            targetPos-=35;
        }
//        if (Math.abs(targetPos-robot.linkage.getPosition())>5) {
//            CommandScheduler.getInstance().schedule(new slideToPosition(targetPos));
//        }

        currentTime=System.nanoTime();
        looptime = currentTime-previousTime;
        previousTime= currentTime;
        telemetry.addData("looptime",looptime);
        telemetry.update();

    }
}