package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue Auto Full", group = "Auto")
public class BlueAutoFull extends AutonBase {
    @Override
    protected Pose2d startPose() {
        return new Pose2d(-(70 - (15.5 / 2)), 23, Math.toRadians(0));
    }

    @Override
    protected TrajectoryActionBuilder buildPath(TrajectoryActionBuilder b) {
        return b
                // Shot #1 at Blue basket on -X side (tags 42-45, dumbShoot)
                .stopAndAdd(dumbShoot(0.57, 1, 1.25))

                // Corner intake at top-left Blue ball rack
                .splineToLinearHeading(new Pose2d(-(70 - 15.5), 23, Math.toRadians(90)), Math.toRadians(90))
                .strafeToLinearHeading(new Vector2d(-(70 - 13.667 / 2), 23), Math.toRadians(90))
                .stopAndAdd(intakeON())
                .stopAndAdd(raiseFlower())
                .strafeToLinearHeading(new Vector2d(-(70 - 13.667 / 2), 70 - 15.5 / 2), Math.toRadians(90))
                .waitSeconds(0.5)
                .stopAndAdd(intakeOff())

                // Return to left wall for Shot #2
                .splineToLinearHeading(new Pose2d(-48, 23, Math.toRadians(90)), Math.toRadians(0))
                .strafeToLinearHeading(new Vector2d(-(70 - (15.5 / 2) + 4), 23), Math.toRadians(0))
                .stopAndAdd(lowerFlower())
                .stopAndAdd(dumbShoot(0.57, 0.98, 1.25))

                // Cross field to right-wall Blue flower
                .strafeToLinearHeading(new Vector2d(-(70 - 13.667 / 2), 46), Math.toRadians(0))
                .strafeToLinearHeading(new Vector2d(24, 46), Math.toRadians(0))
                .splineToLinearHeading(new Pose2d(45, 24, Math.toRadians(0)), Math.toRadians(0))
                .stopAndAdd(lowerFlower())
                .stopAndAdd(intakeOn())
                .strafeToLinearHeading(new Vector2d(62, 24), Math.toRadians(0))
                .waitSeconds(2.5)
                .stopAndAdd(intakeOff())
                .strafeToLinearHeading(new Vector2d(50, 24), Math.toRadians(0))
                .strafeToLinearHeading(new Vector2d(50, 14), Math.toRadians(180))

                // Shot #3 at Blue audience-side (+X) basket (tags 38-41) & park in top-right Blue box
                .stopAndAdd(aimThenShoot(38, 41, 0.37, 0.85, 1.5))
                .stopAndAdd(raiseFlower())
                .strafeToLinearHeading(new Vector2d(45, 55), Math.toRadians(180));
    }
}