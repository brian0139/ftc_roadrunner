package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "RobotTeleOp")
public class RobotTeleOp extends LinearOpMode {
    private static final double INTAKE_DELAY_SEC = 0.05;   // gate opens, then the intake starts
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

        LoopProfiler profiler = new LoopProfiler("drive", "shooter", "turret", "hood/flower", "log", "telemetry");

        while (opModeIsActive()) {
            profiler.start();
            shooter.addStatus(telemetry);                   // flywheel status at the very top
            profiler.show(telemetry);
            drive.update(gamepad1, telemetry);              // gamepad1: driving
            profiler.mark(0);
            stopper.update(gamepad2, shooter.isShooterOn(), shooter.isReadyToFeed(), telemetry);  // opens at speed
            shooter.setFeeding(stopper.isOpenFor(INTAKE_DELAY_SEC));   // intake starts just after the gate
            shooter.update(gamepad1, gamepad2, telemetry);  // intake: both, shooter: gamepad2
            profiler.mark(1);
            turret.update(gamepad2, drive.getHeadingRad(), telemetry);  // gamepad2: turret
            profiler.mark(2);
            hood.update(gamepad2, telemetry);               // gamepad2: hood
            flower.followFlywheel(shooter.isShooterOn());   // flywheel on = down, off = up
            flower.update(gamepad1, telemetry);             // gamepad1: flower
            profiler.mark(3);
            logger.update(gamepad2, turret.getDistanceIn(), hood.getPosition(),
                    shooter.getShooterFraction(), shooter.getTargetTps(), shooter.getMeasuredTps(),
                    shooter.getIntakePower(), shooter.isShooterOn(), telemetry);
            profiler.mark(4);
            telemetry.update();
            profiler.mark(5);
        }

        drive.stop();
        shooter.stop();
        turret.stop();
        stopper.stop();
        hood.stop();
        flower.stop();
    }
}