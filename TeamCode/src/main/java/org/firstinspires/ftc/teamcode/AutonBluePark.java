package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Auton Blue Park", group = "Auto")
public class AutonBluePark extends AutonBase {
    private static final double WALL_Y = 72;          // top wall
    private static final double HALF = 15.5 / 2;      // half the robot's length
    private static final double BOX_LEFT_X = 24;      // left edge of the blue box

    @Override
    protected Pose2d startPose() {
        // Right edge of the robot on the box's left wall, back against the top wall, facing right
        return new Pose2d(BOX_LEFT_X - HALF, WALL_Y - HALF, Math.toRadians(0));
    }

    @Override
    protected TrajectoryActionBuilder buildPath(TrajectoryActionBuilder b) {
        // Drive right into the top-left corner of the box
        return b.strafeTo(new Vector2d(BOX_LEFT_X + HALF, WALL_Y - HALF));
    }
}