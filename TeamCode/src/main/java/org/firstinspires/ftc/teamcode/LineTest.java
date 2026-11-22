package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "LineTest", group = "Test")
public class LineTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Pose2d start = new Pose2d(0, 0, 0);
        MecanumDrive drive = new MecanumDrive(hardwareMap, start);
        waitForStart();

        Actions.runBlocking(drive.actionBuilder(start).lineToX(48).build());          // forward 48
        drive.updatePoseEstimate();
        telemetry.addData("after forward: x", drive.localizer.getPose().position.x);
        telemetry.update();
        sleep(4000);

        Pose2d mid = drive.localizer.getPose();
        Actions.runBlocking(drive.actionBuilder(mid).strafeTo(new Vector2d(mid.position.x, mid.position.y + 48)).build()); // sideways 48
        drive.updatePoseEstimate();
        telemetry.addData("after strafe: y", drive.localizer.getPose().position.y);
        telemetry.update();
        sleep(8000);
    }
}