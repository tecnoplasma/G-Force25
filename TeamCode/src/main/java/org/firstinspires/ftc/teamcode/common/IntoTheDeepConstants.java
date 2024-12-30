package org.firstinspires.ftc.teamcode.common;

import org.firstinspires.ftc.teamcode.common.pathing.localization.Pose;
import org.firstinspires.ftc.teamcode.common.robot.Location;

public class IntoTheDeepConstants {

    public static double[] dropHeights = {1, 2, 3};
    public static Pose redDrivetrainScoringPosition= new Pose(0, 0, 0);
    public static Pose blueDrivetrainScoringPosition= new Pose(0, 0, 0);

    public static Pose redStackIntakingPosition= new Pose(0, 0, 0);
    public static Pose blueStackIntakingPosition= new Pose(0, 0, 0);
    public static final Pose BLUE_BACKDROP_POSITION = new Pose(48, 36, Math.toRadians(-90));
    public static final Pose RED_BACKDROP_POSITION = new Pose(48, 36, Math.toRadians(-90));
    public static Location SIDE = Location.FAR;
    /**
     * Match constants.
     */
    public static boolean IS_AUTO;
//    public static Location ALLIANCE = Location.BLUE;
    public static Location ROUTE = Location.STAGEDOOR;


}

