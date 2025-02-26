package org.firstinspires.ftc.teamcode.common.subsystem;

import org.firstinspires.ftc.teamcode.common.IntoTheDeepConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.util.MathUtils;
import org.firstinspires.ftc.teamcode.common.util.wrappers.JSubsystem;
import org.jetbrains.annotations.NotNull;

public class armSubsystem extends JSubsystem {
    robotHardware robot = robotHardware.getInstance();
    armState pivotState;
    armState pitchState;
    grabberState grabState;
    private double pitchTargetAngle;
    private double pivotTargetAngle;
    private double grabberPos;
    private double rollAngle = 0;
    private double targetRollAngle = 0;
    private double botVoltage = 12;

    public enum armState{
        wait,
        drop,
        pick,
        hold,
        chuck,
        softchuck,
        wallpick,
        human,
        daysbeforedrop
    }
    public enum grabberState{
        grab,
        release
    }
    public armSubsystem() {
        if (IntoTheDeepConstants.IS_AUTO){
            pivotState = armState.daysbeforedrop;
            pitchState = armState.daysbeforedrop;
            grabState = grabberState.grab;
        }
        else {
            pivotState = armState.hold;
            pitchState = armState.hold;
            grabState = grabberState.release;
        }
    }

    @Override
    public void read(){

    }
    @Override
    public void periodic() {
        // TODO: wait and transfer values not put
        if (rollAngle<0) rollAngle=Math.toRadians(180);
        if (rollAngle>Math.toRadians(180)) rollAngle=Math.toRadians(0);
        switch(pitchState){
            case wait:
                pitchTargetAngle = robotConstants.waitPitch;
                break;
            case drop:
                pitchTargetAngle = robotConstants.dropPitch;
                break;
            case pick:
                pitchTargetAngle = getPitchAngle();
                break;
            case hold:
                pitchTargetAngle = robotConstants.holdPitch;
                break;
            case chuck:
                pitchTargetAngle = robotConstants.chuckPitch;
                break;
            case wallpick:
                pitchTargetAngle = robotConstants.wallpickPitch;
                break;
            case human:
                pitchTargetAngle = robotConstants.humanPitch;
                break;
            case daysbeforedrop:
                pitchTargetAngle = robotConstants.daysbeforedropPitch;
                break;
        }
        switch (pivotState){
            case wait:
                pivotTargetAngle = robotConstants.waitPivot;
                targetRollAngle = Math.toRadians(90); // was 0
                break;
            case drop:
                pivotTargetAngle = robotConstants.dropPivot;
                targetRollAngle = 0;
                break;
            case pick:
                pivotTargetAngle = getPivotAngle();
                targetRollAngle = rollAngle;
                break;
            case hold:
                pivotTargetAngle = robotConstants.holdPivot;
                targetRollAngle = rollAngle;
                break;
            case chuck:
                pivotTargetAngle = robotConstants.chuckPivot;
                targetRollAngle = Math.toRadians(90); // was 0
                break;
            case softchuck:
                pivotTargetAngle = robotConstants.chuckPivot;
                targetRollAngle = Math.toRadians(0); // was 0
                break;
            case wallpick:
                pivotTargetAngle = robotConstants.wallpickPivot;
                targetRollAngle = 0;
                break;
            case human:
                pivotTargetAngle = robotConstants.humanPivot;
                break;
            case daysbeforedrop:
                pivotTargetAngle = robotConstants.daysbeforedropPivot;
                targetRollAngle = 0;
                break;
        }
        switch(grabState){
            case release:
                grabberPos = robotConstants.releasePos;
                break;
            case grab:
                grabberPos = robotConstants.grabPos;
                break;
        }


    }
    @Override
    public void write() {
        robot.pitch.setAngle(pitchTargetAngle);
        robot.pivot.setAngle(pivotTargetAngle);
        robot.grabber.setPosition(grabberPos);
        robot.roll.setAngle(targetRollAngle);
    }
    @Override
    public void reset() {
        pitchState = armState.wait;
        pivotState = armState.wait;
        grabState = grabberState.release;

    }
    public boolean isReached(){
        return (robot.lift.hasReached());
    }
    private double getPivotAngle(){
        return robotConstants.pickPivot - getSlideNorm(robot.linkage.getPosition())*11;
    }

    private double getPitchAngle() {
        return robotConstants.pickPitch + getSlideNorm(robot.linkage.getPosition())*9;
    }
    public double getSlideNorm(double slideticks){
        return slideticks/robotConstants.slideRowMaxHorizontal;
    }


    public void setRollAngle(double angle){
        rollAngle = angle;
    }
    public void changeRollAngle(double angle){
        rollAngle += angle;
    }
    public double getRollAngle(){return rollAngle;}
    public void updatePitchState(@NotNull armState state) {
        this.pitchState = state;
    }
    public void updatePivotState(@NotNull armState state) {
        this.pivotState = state;
    }
    public void updateGrabberState(@NotNull grabberState state) {
        this.grabState = state;
    }
    public grabberState getGrabState(){
        return grabState;
    }
    public armState getPivotState(){
        return pivotState;
    }
    public armState getPitchState(){
        return pitchState;
    }

}