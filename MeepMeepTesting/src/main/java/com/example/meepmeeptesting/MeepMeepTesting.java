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
                        drive.trajectorySequenceBuilder(new Pose2d(-70 + (15.5 / 2), 23, Math.toRadians(0)))
                                .waitSeconds(2)
                                .splineToLinearHeading(new Pose2d(-60.6, 64, Math.toRadians(180)), Math.toRadians(180))
//                                .lineToLinearHeading(new Pose2d(70 - 13.667 / 2, 70 - 15.5 / 2, Math.toRadians(0)))
                                .waitSeconds(1.5)
                                .lineToLinearHeading(new Pose2d(0,46, Math.toRadians(180)))
                                .lineToLinearHeading(new Pose2d(20,57, Math.toRadians(270)))
//                                .waitSeconds(2)
//                                .lineToLinearHeading(new Pose2d(-49,(-67+15.5/2),Math.toRadians(90)))
                                .build()
                );

        // Set field image
        meepMeep.setBackground(field)
                .setDarkMode(true)
                // Background opacity from 0-1
                .setBackgroundAlpha(1f)
                .addEntity(myBot)
                .start();
    }
}