package org.firstinspires.ftc.teamcode.common.subsystem;



import org.firstinspires.ftc.teamcode.common.IntoTheDeepConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.robot.sensors.Sensors;
import org.firstinspires.ftc.teamcode.common.util.MathUtils;
import org.firstinspires.ftc.teamcode.common.util.wrappers.JActuator;
import org.firstinspires.ftc.teamcode.common.util.wrappers.JSubsystem;
import org.jetbrains.annotations.NotNull;

public class linkageSubsystem extends JSubsystem {
    robotHardware robot = robotHardware.getInstance();
    public int slideTargetPosition = 0;
    private double linkTargetAngle = 0;
    linkageState state;
    public enum linkageState{
        down,
        up,
        rungtouch
    }
    public linkageSubsystem() {
        if (IntoTheDeepConstants.IS_AUTO){
            state = linkageState.up;
        }
        else {
            state = linkageState.down;
        }
    }

    @Override
    public void read(){
        robot.linkage.read();
        robot.lift.read();
    }
    @Override
    public void periodic() {
        switch(state){
            case down:
                linkTargetAngle = robotConstants.linkageDown;
                robot.linkage.setErrorTolerance(Math.toRadians(5));
                slideTargetPosition = (int)MathUtils.clamp(slideTargetPosition,0,robotConstants.slideRowMaxHorizontal);
                robot.lift.setPIDController(robotConstants.slideControllerDown);
                robot.lift.setFeedforward(JActuator.FeedforwardMode.CONSTANT, robotConstants.slideFFDown);
                break;
            case up:
                linkTargetAngle = robotConstants.linkageUp;
                robot.linkage.setErrorTolerance(Math.toRadians(3));
                robot.lift.setPIDController(robotConstants.slideControllerUp);
                robot.lift.setFeedforward(JActuator.FeedforwardMode.CONSTANT, robotConstants.slideFFUp);
                break;
            case rungtouch:
                linkTargetAngle = robotConstants.linkageRungTouch;
                robot.linkage.setErrorTolerance(Math.toRadians(1));
                slideTargetPosition = 0;
                break;
        }

        if (robot.linkage.hasReached()){
            if (state==linkageState.down)
                robot.linkage.setPIDController(robotConstants.blankController);
            robot.linkage.setFeedforward(JActuator.FeedforwardMode.NONE, 0);
        }
        else {
            slideTargetPosition=0;
            robot.linkage.setPIDController(robotConstants.linkageController);
            robot.linkage.setFeedforward(JActuator.FeedforwardMode.ANGLE_BASED, robotConstants.linkageFF);
        }
        slideTargetPosition = (int)MathUtils.clamp(slideTargetPosition,0,robotConstants.slideRowMax);
        linkTargetAngle = MathUtils.clamp(linkTargetAngle,robotConstants.linkageUp,robotConstants.linkageDown);
        robot.linkage.setTargetPosition(linkTargetAngle);
        robot.lift.setTargetPosition(slideTargetPosition);
        robot.linkage.periodic();
        robot.lift.periodic();
    }
    @Override
    public void write() {
        robot.linkage.write();
        robot.lift.write();
    }


    @Override
    public void reset() {
        state = linkageState.up;
    }
    public void updateState(@NotNull linkageState state) {
        this.state = state;
    }
    public linkageState getLinkageState() {
        return state;
    }
    public void setTargetPosition(int position){
        slideTargetPosition = position;
    }
    public void changeTargetPosition(int position){
        slideTargetPosition += position;
    }
    public void setFeedForward(double ff){
        robot.lift.setFeedforward(JActuator.FeedforwardMode.CONSTANT, ff);
    }
    public boolean hasSlideReached(){
        return robot.lift.hasReached();
    }
    public boolean hasLinkReached(){
        return robot.linkage.hasReached();
    }
}