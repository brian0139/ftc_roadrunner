package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Action;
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

    private Pose2d reshootPose() {
        return new Pose2d(-(70 - (15.5 / 2) + 4), 23, Math.toRadians(0));
    }

    // Start of the far-side routine. Both branches below finish here.
    private Pose2d farSidePose() {
        return new Pose2d(45, 24, Math.toRadians(0));
    }

    private Action reshootThenCross() {
        return from(reshootPose())
                .stopAndAdd(dumbShoot(0.57, 0.98, 1.25))
                .strafeToLinearHeading(new Vector2d(-(70 - 13.667 / 2), 46), Math.toRadians(0))
                .strafeToLinearHeading(new Vector2d(24, 46), Math.toRadians(0))
                .splineToLinearHeading(farSidePose(), Math.toRadians(0))
                .build();
    }

    private Action crossThenShoot() {
        return from(reshootPose())
                .strafeToLinearHeading(new Vector2d(-(70 - 13.667 / 2), 46), Math.toRadians(0))
                .strafeToLinearHeading(new Vector2d(24, 46), Math.toRadians(0))
                .strafeToLinearHeading(new Vector2d(50, 14), Math.toRadians(180))
                .stopAndAdd(aimThenShoot(38, 41, 0.37, 0.85, 1.5))
                .strafeToLinearHeading(new Vector2d(45, 24), Math.toRadians(0))
                .build();
    }

    private Action farSide() {
        return from(farSidePose())
                .stopAndAdd(lowerFlower())
                .stopAndAdd(intakeOn())
                .strafeToLinearHeading(new Vector2d(62, 24), Math.toRadians(0))
                .waitSeconds(2.5)
                .stopAndAdd(intakeOff())
                .strafeToLinearHeading(new Vector2d(50, 24), Math.toRadians(0))
                .strafeToLinearHeading(new Vector2d(50, 14), Math.toRadians(180))
                // Shoot the 38-41 CELL, then park in the top-right Blue box
                .stopAndAdd(aimThenShoot(38, 41, 0.37, 0.85, 1.5))
                .stopAndAdd(raiseFlower())
                .strafeToLinearHeading(new Vector2d(45, 55), Math.toRadians(180))
                .build();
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
                // Look for the starting CELL. Still up: shoot it again. Tipped: take these balls to the other side.
                .stopAndAdd(ifCellStillUp(42, 45, reshootThenCross(), crossThenShoot()))
                .stopAndAdd(farSide());
    }
}