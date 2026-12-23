package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "RobotTeleOp")
public class RobotTeleOp extends LinearOpMode {
    private final DriveSubsystem drive = new DriveSubsystem();
    private final ShotLogger logger = new ShotLogger();
    private final ShooterSubsystem shooter = new ShooterSubsystem();
    private final TurretSubsystem turret = new TurretSubsystem();
    private final ShooterStopperSubsystem stopper = new ShooterStopperSubsystem();
    private final HoodSubsystem hood = new HoodSubsystem();
    private final FlowerIntakeSubsystem flower = new FlowerIntakeSubsystem();

    @Override
    public void runOpMode() {
        // Bulk caching: reads from each hub (encoders, velocity, analog) are fetched once per loop
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drive.init(hardwareMap);
        shooter.init(hardwareMap);
        turret.init(hardwareMap);
        stopper.init(hardwareMap);
        hood.init(hardwareMap);
        flower.init(hardwareMap);

        // Alliance select during init (gamepad2): B = red, X = blue
        boolean blue = false;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad2.b) blue = false;
            if (gamepad2.x) blue = true;
            telemetry.addData("Alliance", blue ? "BLUE" : "RED");
            telemetry.addLine("Gamepad2: B = red, X = blue");
            telemetry.update();
        }
        turret.setAlliance(blue);

        while (opModeIsActive()) {
            shooter.addStatus(telemetry);                   // flywheel status at the very top
            drive.update(gamepad1, telemetry);              // gamepad1: driving
            stopper.update(gamepad2, telemetry);            // gamepad2: stopper
            shooter.setFeeding(stopper.isOpen());
            shooter.update(gamepad1, gamepad2, telemetry);  // intake: both, shooter: gamepad2
            turret.update(gamepad2, telemetry);             // gamepad2: turret
            hood.update(gamepad2, telemetry);               // gamepad2: hood
            flower.followFlywheel(shooter.isShooterOn());   // flywheel on = down, off = up
            flower.update(gamepad1, telemetry);             // gamepad1: flower
            logger.update(gamepad2, turret.getDistanceIn(), hood.getPosition(),
                    shooter.getShooterFraction(), shooter.getTargetTps(), shooter.getMeasuredTps(),
                    shooter.getIntakePower(), shooter.isShooterOn(), telemetry);
            telemetry.update();
        }

        drive.stop();
        shooter.stop();
        turret.stop();
        stopper.stop();
        hood.stop();
        flower.stop();
    }
}