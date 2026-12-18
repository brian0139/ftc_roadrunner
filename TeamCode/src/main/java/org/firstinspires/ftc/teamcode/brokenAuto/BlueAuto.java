//package org.firstinspires.ftc.teamcode;
//
//import com.acmerobotics.roadrunner.Pose2d;
//import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
//import com.acmerobotics.roadrunner.Vector2d;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//
//@Autonomous(name = "Blue Auto", group = "Auto")
//public class BlueAuto extends AutonBase {
//    @Override
//    protected Pose2d startPose() {
//        return new Pose2d(70 - (15.5 / 2), 23, Math.toRadians(180));
//    }
//
//    @Override
//    protected TrajectoryActionBuilder buildPath(TrajectoryActionBuilder b) {
//        return b
//                .stopAndAdd(aimThenShoot(38, 41,  1.25))   // first shot: 38-41
//                .splineToLinearHeading(new Pose2d(54.6, 70 - (15.5 / 2), Math.toRadians(0)), Math.toRadians(0))
//                .strafeToLinearHeading(new Vector2d(70 - 13.667 / 2, 70 - 15.5 / 2), Math.toRadians(0))
//                .stopAndAdd(intakeBalls(1.5))
//                .strafeToLinearHeading(new Vector2d(0,46), Math.toRadians(180))
//                .strafeToLinearHeading(new Vector2d(20,57), Math.toRadians(0));
//
//    }
//}