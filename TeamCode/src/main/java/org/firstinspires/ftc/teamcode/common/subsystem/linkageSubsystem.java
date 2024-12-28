package org.firstinspires.ftc.teamcode.common.subsystem;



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
    private int slideTargetRow = 0;
    private double linkTargetAngle = 0;
    linkageState state = linkageState.up;
    public enum linkageState{
        down,
        up,
        ninty
    }
    public linkageSubsystem() {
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
//                if(slideTargetRow>1){
//                    slideTargetPosition = (int)MathUtils.clamp(slideTargetRow-1,-1,5)*robotConstants.slideRowIncreaseTicks+robotConstants.slideFirstRowTicks;}
//                else{
//                    slideTargetPosition = 0;
//                }
                slideTargetPosition = (int)MathUtils.clamp(slideTargetPosition,0,2300);
                robot.lift.setPIDController(robotConstants.slideControllerDown);
                robot.lift.setFeedforward(JActuator.FeedforwardMode.CONSTANT, robotConstants.slideFFDown);
                break;
            case up:
                linkTargetAngle = robotConstants.linkageUp;
                robot.linkage.setErrorTolerance(Math.toRadians(5));
//                 if(slideTargetRow>1){
//                     slideTargetPosition = (int)MathUtils.clamp(slideTargetRow-1,-1,12)*robotConstants.slideRowIncreaseTicks+robotConstants.slideFirstRowTicks;}
//                 else{
//                     slideTargetPosition = 0;
//                 }
                robot.lift.setPIDController(robotConstants.slideControllerUp);
                robot.lift.setFeedforward(JActuator.FeedforwardMode.CONSTANT, robotConstants.slideFFUp);
                break;
            case ninty:
                linkTargetAngle = robotConstants.linkageNinty;
                robot.linkage.setErrorTolerance(Math.toRadians(1));
//                if(slideTargetRow>1){
//                    slideTargetPosition = (int)MathUtils.clamp(slideTargetRow-1,-1,5)*robotConstants.slideRowIncreaseTicks+robotConstants.slideFirstRowTicks;}
//                else{
//                    slideTargetPosition = 0;
//                }
                robot.lift.setPIDController(robotConstants.slideControllerUp);
                robot.lift.setFeedforward(JActuator.FeedforwardMode.CONSTANT, robotConstants.slideFFUp);
                break;
        }

        if (robot.linkage.hasReached() && state==linkageState.down){
            robot.linkage.setPIDController(robotConstants.blankController);
            robot.linkage.setFeedforward(JActuator.FeedforwardMode.NONE, 0);
        }
        else {
//            slideTargetPosition=0;
            robot.linkage.setPIDController(robotConstants.linkageController);
            robot.linkage.setFeedforward(JActuator.FeedforwardMode.ANGLE_BASED, robotConstants.linkageFF);
        }
        if (robot.boolSubscriber(Sensors.SensorType.SLIDE_LIMIT)) {

        }
        slideTargetPosition = (int)MathUtils.clamp(slideTargetPosition,0,robotConstants.slideRowMax);
        robot.linkage.setTargetPosition(linkTargetAngle);
        robot.linkage.periodic();
        robot.lift.setTargetPosition(slideTargetPosition);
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
    public void setSlideTargetRow(int row){
        slideTargetRow = row;
    }
    public int getSlideTargetRow() {
        return slideTargetRow;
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