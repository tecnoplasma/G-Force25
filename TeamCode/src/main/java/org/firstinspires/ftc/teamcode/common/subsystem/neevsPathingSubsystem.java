package org.firstinspires.ftc.teamcode.common.subsystem;

import static org.firstinspires.ftc.teamcode.common.robot.robotConstants.largeDrivePIDFFeedForward;
import static org.firstinspires.ftc.teamcode.common.robot.robotConstants.largeHeadingPIDFFeedForward;
import static org.firstinspires.ftc.teamcode.common.robot.robotConstants.yPIDFCoefficients;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.common.pathing.follower.DriveVectorScaler;
import org.firstinspires.ftc.teamcode.common.pathing.localization.Pose;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.BezierPoint;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.MathFunctions;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.PathBuilder;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.PathCallback;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.Point;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.Vector;
import org.firstinspires.ftc.teamcode.common.pathing.util.DashboardPoseTracker;
import org.firstinspires.ftc.teamcode.common.pathing.util.Drawing;
import org.firstinspires.ftc.teamcode.common.pathing.util.PIDFController;
import org.firstinspires.ftc.teamcode.common.robot.robotConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.util.wrappers.JSubsystem;

import java.util.ArrayList;

/**
 * This is the Follower class. It handles the actual following of the paths and all the on-the-fly
 * calculations that are relevant for movement.
 *
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Aaron Yang - 10158 Scott's Bots
 * @author Harrison Womack - 10158 Scott's Bots
 * @version 1.0, 3/4/2024
 */
@Config
public class neevsPathingSubsystem extends JSubsystem {
    private final robotHardware robot = robotHardware.getInstance();

    double frontLeftPower;
    double frontRightPower;
    double backLeftPower;
    double backRightPower;
    private boolean isBusy;
    private boolean isKindaBusy;
    private boolean auto = true;

    public double xError;
    public double yError;
    public double headingError;

    private Pose targetPose;
    private Pose currentPose;

    private PIDFController xPIDF = new PIDFController(robotConstants.xPIDFCoefficients);
    private PIDFController yPIDF = new PIDFController(robotConstants.yPIDFCoefficients);
    private PIDFController headingPIDF = new PIDFController(robotConstants.headingPIDFCoefficients);


    public neevsPathingSubsystem(boolean setAuto) {
        setAuto(setAuto);
        initialize();
    }

    public void initialize() {
        robot.poseUpdater.setStartingPose(new Pose(0,0,0));
    }

    /**
     * This returns the current pose from the PoseUpdater.
     *
     * @return returns the pose
     */
    public Pose getPose() {
        return robot.poseUpdater.getPose();
    }

    public void setTargetPose(Pose pose){
        targetPose=pose;
    }
    public Pose getTargetPose(){
        return targetPose;
    }

    /**
     * This calls an update to the PoseUpdater, which updates the robot's current position estimate.
     * This also updates all the Follower's PIDFs, which updates the motor powers.
     */
    @Override
    public void periodic() {
        if (auto) {
            currentPose = getPose();
            getxError();
            getyError();
            getHeadingError();
            double drive=Math.min(1,xPIDF.runPIDF());
            double strafe=-Math.min(1,yPIDF.runPIDF());
            double rotate=-Math.min(1,headingPIDF.runPIDF());
            isBusy = isitbusyFr();
            isKindaBusy = isitKindabusy();
            frontLeftPower = drive + strafe + rotate;
            frontRightPower = drive - strafe - rotate;
            backLeftPower = drive - strafe + rotate;
            backRightPower = drive + strafe - rotate;
        }
    }


    public void write() {
        if (auto) {
            robot.leftFront.setPower(frontLeftPower);
            robot.rightFront.setPower(frontRightPower);
            robot.leftRear.setPower(backLeftPower);
            robot.rightRear.setPower(backRightPower);
        }
    }

    public boolean isBusy() {
        return isBusy;
    }
    public boolean isKindaBusy() {
        return isKindaBusy;
    }
    private boolean isitbusyFr(){
        return !(targetPose.roughlyEquals(currentPose,0.5));
    }
    private boolean isitKindabusy(){
        return (xPIDF.P()>0.5 || yPIDF.P()>0.5);
        //return (Math.abs(targetPose.getX()-currentPose.getX())>3) || (Math.abs(targetPose.getY()-currentPose.getY())>3);
    }

    public double getxError() {
        double globalXError = targetPose.getX() - currentPose.getX();
        double globalYError = targetPose.getY() - currentPose.getY();

        // Convert errors to the robot's local coordinate frame
        double theta = currentPose.getHeading(); // Robot's heading in radians

        xError = globalXError * Math.cos(theta) + globalYError * Math.sin(theta);
        xPIDF.updateError(xError);

        return xError;
    }
    public double getyError() {
        double globalXError = targetPose.getX() - currentPose.getX();
        double globalYError = targetPose.getY() - currentPose.getY();

        // Convert errors to the robot's local coordinate frame
        double theta = currentPose.getHeading(); // Robot's heading in radians

        yError = -globalXError * Math.sin(theta) + globalYError * Math.cos(theta);
        yPIDF.updateError(yError);

        return yError;
    }
    public double getHeadingError() {
        double targetHeading = targetPose.getHeading();
        double currentHeading = currentPose.getHeading();

        // Normalize headings to [0, 2π)
        targetHeading = targetHeading % (2 * Math.PI);
        currentHeading = currentHeading % (2 * Math.PI);

        // Calculate raw error and normalize to [-π, π)
        double rawError = targetHeading - currentHeading;
        headingError = rawError - (2 * Math.PI) * Math.floor((rawError + Math.PI) / (2 * Math.PI));

//        headingPIDF.updateError(headingError);
        if (Math.abs(headingError) > Math.toRadians(1)) {
            headingPIDF.updateError(headingError);
        } else {
            headingError = 0;

        }

        return headingError;
    }

    public void setAuto(boolean set) {
        auto = set;
    }

    public void telemetryDebug(MultipleTelemetry telemetry) {
        telemetry.addData("follower busy", isBusy());
        telemetry.addData("heading error", headingError);
//        telemetry.addData("heading vector magnitude", headingVector.getMagnitude());
//        telemetry.addData("translational error magnitude", getTranslationalError().getMagnitude());
//        telemetry.addData("translational error direction", getTranslationalError().getTheta());
        telemetry.addData("x", getPose().getX());
        telemetry.addData("y", getPose().getY());
        telemetry.addData("heading", getPose().getHeading());
        telemetry.addData("total heading", robot.poseUpdater.getTotalHeading());
        telemetry.update();
//        if (drawOnDashboard) {
//            Drawing.drawDebug(this);
//        }
    }

    @Override
    public void read(){}
    @Override
    public void reset(){
//        breakFollowing();
    }
}