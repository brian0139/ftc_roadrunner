//package org.firstinspires.ftc.teamcode;
//
//import com.acmerobotics.roadrunner.Pose2d;
//import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
//import com.acmerobotics.roadrunner.Vector2d;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//
//@Autonomous(name = "Blue Auto (Aaron)", group = "Auto")
//public class BlueAuto_Aaron extends AutonBase {
//
//    @Override
//    protected Pose2d startPose() {
//        // mirrored start pose: same X, Y positive, facing north (0°)
//        return new Pose2d(70 - (15.5 / 2), 23, 0);
//    }
//
//    @Override
//    protected TrajectoryActionBuilder buildPath(TrajectoryActionBuilder b) {
//        return b
//                // first shot – aim at the red basket (south side)
//                .stopAndAdd(aimThenShoot(34, -37, 1.25))
//                // go to the blue alliance station (north‑east)
//                .splineToLinearHeading(new Pose2d(54.6, 62.25, 0),Math.toRadians(0))
//                // strafe to the same corner, now facing north
//                .strafeToLinearHeading(new Vector2d(70 - 13.667 / 2, 62.25),0) // X unchanged, Y mirrored
//                // pick up the balls at the corner
//                .stopAndAdd(intakeBalls(1.5))
//                // strafe to the next waypoint, now facing north
//                .strafeToLinearHeading(new Vector2d(47, 46),0)                 // Y mirrored
//                // travel to the second blue basket location
//                .splineToLinearHeading(new Pose2d(-38, 22, 0),0)               // Y mirrored
//                // second shot – aim at the red basket (south side)
//                .stopAndAdd(aimThenShoot(30, -33, 2))
//                // park on the blue side (west side), facing west
//                .strafeToLinearHeading(new Vector2d(-49, 62.25), Math.toRadians(270));               // 270° = west
//    }
//}