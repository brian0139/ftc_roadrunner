package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.Vector;

@Autonomous(name = "Red Auto Park", group = "Auto")
public class RedAutoPark extends AutonBase {
    @Override
    protected Pose2d startPose() {
        return new Pose2d(-10, -70+(15.5/2), Math.toRadians(180));
    }

    @Override
    protected TrajectoryActionBuilder buildPath(TrajectoryActionBuilder b) {
        return b
                .strafeTo(new Vector2d(-49,-70+(15.5/2)));
    }
}