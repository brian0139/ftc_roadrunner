package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red Auto Full", group = "Auto")
public class RedAutoFull extends AutonBase {
    @Override
    protected Pose2d startPose() {
        return new Pose2d(70 - (15.5 / 2), -23, Math.toRadians(180));
    }

    @Override
    protected TrajectoryActionBuilder buildPath(TrajectoryActionBuilder b) {
        return b
                .stopAndAdd(aimThenShoot(34, 37, 1.25))   // first shot at the 34-37 basket
                .splineToLinearHeading(new Pose2d(54.6, -70 + (15.5 / 2), Math.toRadians(0)), Math.toRadians(0))
                .strafeToLinearHeading(new Vector2d(70 - 13.667 / 2, -70 + 15.5 / 2), Math.toRadians(0))
                .stopAndAdd(intakeBalls(1.5))                // pick up the balls at the corner
                .strafeToLinearHeading(new Vector2d(47, -46), Math.toRadians(180))
                .splineToLinearHeading(new Pose2d(-38, -22, Math.toRadians(0)), Math.toRadians(0))
                .stopAndAdd(aimThenShoot(30, 33, 2))         // second shot at the other basket (30-33)
                .strafeToLinearHeading(new Vector2d(-49, -70 + 15.5 / 2), Math.toRadians(90));   // park
    }
}