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
        up
    }
    public linkageSubsystem() {
    }

    @Override
    public void read(){
//        robot.linkage.read();
//        robot.lift.read();
    }
    @Override
    public void periodic() {
        switch(state){
            case down:
                linkTargetAngle = robotConstants.linkageDown;
                if(slideTargetRow>1){
                    slideTargetPosition = (int)MathUtils.clamp(slideTargetRow-1,-1,5)*robotConstants.slideRowIncreaseTicks+robotConstants.slideFirstRowTicks;}
                else{
                    slideTargetPosition = 0;
                }
                robot.lift.setTargetPosition(0);
                robot.lift.setPIDController(robotConstants.slideControllerDown);
                robot.lift.setFeedforward(JActuator.FeedforwardMode.CONSTANT, robotConstants.slideFFDown);
                break;
            case up:
                linkTargetAngle = robotConstants.linkageUp;
                 if(slideTargetRow>1){
                     slideTargetPosition = (int)MathUtils.clamp(slideTargetRow-1,-1,5)*robotConstants.slideRowIncreaseTicks+robotConstants.slideFirstRowTicks;}
                 else{
                     slideTargetPosition = 0;
                 }
                robot.lift.setTargetPosition(0);
                robot.lift.setPIDController(robotConstants.slideControllerUp);
                robot.lift.setFeedforward(JActuator.FeedforwardMode.CONSTANT, robotConstants.slideFFUp);
                break;
        }
        robot.linkage.setTargetPosition(MathUtils.clamp(linkTargetAngle,robotConstants.linkageUp,robotConstants.linkageDown));
        robot.linkage.setFeedforward(JActuator.FeedforwardMode.CONSTANT,Math.cos(linkTargetAngle/robot.doubleSubscriber(Sensors.SensorType.LINKAGE_POTENTIO))*robotConstants.linkageFF);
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
    public void setTargetPosition(int position){
        slideTargetPosition = position;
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
}