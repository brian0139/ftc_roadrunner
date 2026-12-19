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
//                .stopAndAdd(aimThenShoot(34, 37, 0.57,0.98,1.25))   // first shot at the 34-37 basket
                .stopAndAdd(dumbShoot(0.57,1,1.25))   // first shot at the 34-37 basket
                .splineToLinearHeading(new Pose2d(70-15.5,-23,Math.toRadians(270)),Math.toRadians(270))
                .strafeToLinearHeading(new Vector2d((70-13.667/2), -23), Math.toRadians(270)) //
                .stopAndAdd(intakeON())
                .stopAndAdd(raiseFlower())
                .strafeToLinearHeading(new Vector2d((70-13.667/2),(-70+15.5/2)),Math.toRadians(270))
                .waitSeconds(0.5)
                .stopAndAdd(intakeOff())

                .splineToLinearHeading(new Pose2d(48,-23,Math.toRadians(270)),Math.toRadians(180))
                .strafeToLinearHeading(new Vector2d(70 - (15.5 / 2)+4, -23), Math.toRadians(180))
                .stopAndAdd(lowerFlower())
//                .stopAndAdd(aimThenShoot(34, 37, 0.57,0.98,1.25))
                .stopAndAdd(dumbShoot(0.57,0.98,1.25))

                .strafeToLinearHeading(new Vector2d((70-13.667/2), -46), Math.toRadians(180))
                .strafeToLinearHeading(new Vector2d(-24, -46), Math.toRadians(180))
//                .splineToLinearHeading(new Pose2d(-50, -10, Math.toRadians(0)), Math.toRadians(0))
//                .stopAndAdd(aimThenShoot(30, 33,0.37, 0.85,1.5))         // second shot at the other basket (30-33)
//
                .splineToLinearHeading(new Pose2d(-45, -30, Math.toRadians(180)), Math.toRadians(180))
                .stopAndAdd(lowerFlower())
                .stopAndAdd(intakeOn())
                .strafeToLinearHeading(new Vector2d(-64, -30), Math.toRadians(180)) // turn to flower
                .waitSeconds(2.5)
                .stopAndAdd(intakeOff())
                .strafeToLinearHeading(new Vector2d(-50,-30),Math.toRadians(180)) //reverse
                .strafeToLinearHeading(new Vector2d(-50,-14),Math.toRadians(0)) //turn to shoot

                .stopAndAdd(aimThenShoot(30, 33,0.37, 0.85,1.5))         // third shot at the other basket (30-33)
                //.strafeTo(new Vector2d(-50,-22))
                .stopAndAdd(raiseFlower())
                .strafeToLinearHeading(new Vector2d(-45, -70+13.667/2+2), Math.toRadians(0)); // park
    }
}