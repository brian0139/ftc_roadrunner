package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;

import org.rowlandhall.meepmeep.MeepMeep;
import org.rowlandhall.meepmeep.core.colorscheme.scheme.ColorSchemeRedDark;
import org.rowlandhall.meepmeep.roadrunner.DefaultBotBuilder;
import org.rowlandhall.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

import java.awt.Image;
import java.io.IOException;
import javax.imageio.ImageIO;

public class MeepMeepTesting {
    public static void main(String[] args) throws IOException {
        // Declare a MeepMeep instance
        // With a field size of 800 pixels
        MeepMeep meepMeep = new MeepMeep(800);

        // Load the custom BioBuzz field image from src/main/resources
        Image field = ImageIO.read(MeepMeepTesting.class.getResourceAsStream("/biobuzz_field.png"));

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                .setDimensions(13.667,15.5)
                // Required: Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 15)
                // Option: Set theme. Default = ColorSchemeRedDark()
                .setColorScheme(new ColorSchemeRedDark())
                .followTrajectorySequence(drive ->
                        drive.trajectorySequenceBuilder(new Pose2d(70 - (15.5 / 2), -23, Math.toRadians(180)))
//                                .stopAndAdd(aimThenShoot(34, 37, 1.25))   // first shot at the 34-37 basket
                                .lineToLinearHeading(new Pose2d(50,-27, Math.toRadians(270)))
                                .lineTo(new Vector2d(70-(15.5/2),-35))
//                                .stopAndAdd(intakeOn())
//                                .stopAndAdd(raiseFlower())
                                .lineTo(new Vector2d(70-15.5/2,-70+13.33))
                                .waitSeconds(0.5)
//                                .stopAndAdd(intakeOff())
//                .splineToLinearHeading(new Pose2d(54.6, -70 + (15.5 / 2), Math.toRadians(0)), Math.toRadians(0))
//                .strafeToLinearHeading(new Vector2d(70 - 13.667 / 2, -70 + 15.5 / 2), Math.toRadians(0))
//                .stopAndAdd(intakeBalls(1.5))                // pick up the balls at the corner
                                .lineToLinearHeading(new Pose2d(0, -46, Math.toRadians(180)))
                                .splineToLinearHeading(new Pose2d(-50, -22, Math.toRadians(0)), Math.toRadians(0))
                                .lineToLinearHeading(new Pose2d(-55,-22, Math.toRadians(180)))
                                .lineTo(new Vector2d(-50,-22))
                                .lineToLinearHeading(new Pose2d(-20,-56,Math.toRadians(0)))

//                                .stopAndAdd(aimThenShoot(30, 33, 2))         // second shot at the other basket (30-33)
//                                .lineToLinearHeading(new Pose2d(-49, -70 + 15.5 / 2, Math.toRadians(90)))
                                .build());

        // Set field image
        meepMeep.setBackground(field)
                .setDarkMode(true)
                // Background opacity from 0-1
                .setBackgroundAlpha(1f)
                .addEntity(myBot)
                .start();
    }
}