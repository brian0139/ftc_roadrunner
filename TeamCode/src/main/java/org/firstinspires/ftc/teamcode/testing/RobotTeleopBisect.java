package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.DriveSubsystem;
import org.firstinspires.ftc.teamcode.FlowerIntakeSubsystem;
import org.firstinspires.ftc.teamcode.HoodSubsystem;
import org.firstinspires.ftc.teamcode.ShooterStopperSubsystem;
import org.firstinspires.ftc.teamcode.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.TurretSubsystem;

@TeleOp(name = "RobotTeleopBisect", group = "Test")
public class RobotTeleopBisect extends LinearOpMode {
    // Start with everything false (hood only), then flip ONE to true at a time
    private static final boolean USE_DRIVE = false;
    private static final boolean USE_SHOOTER = true;
    private static final boolean USE_STOPPER = true;
    private static final boolean USE_TURRET = false;
    private static final boolean USE_FLOWER = false;

    private final DriveSubsystem drive = new DriveSubsystem();
    private final ShooterSubsystem shooter = new ShooterSubsystem();
    private final TurretSubsystem turret = new TurretSubsystem();
    private final ShooterStopperSubsystem stopper = new ShooterStopperSubsystem();
    private final HoodSubsystem hood = new HoodSubsystem();
    private final FlowerIntakeSubsystem flower = new FlowerIntakeSubsystem();

    @Override
    public void runOpMode() {
        if (USE_DRIVE) drive.init(hardwareMap);
        if (USE_SHOOTER) shooter.init(hardwareMap);
        if (USE_TURRET) turret.init(hardwareMap);
        if (USE_STOPPER) stopper.init(hardwareMap);
        if (USE_FLOWER) flower.init(hardwareMap);
        hood.init(hardwareMap);

        waitForStart();

        ElapsedTime loopTimer = new ElapsedTime();
        double worstMs = 0;

        while (opModeIsActive()) {
            double ms = loopTimer.milliseconds();
            loopTimer.reset();
            worstMs = Math.max(worstMs, ms);
            telemetry.addData("loop ms", "%.0f (worst %.0f)", ms, worstMs);

            if (USE_DRIVE) drive.update(gamepad1, telemetry);
            if (USE_STOPPER) stopper.update(gamepad2, telemetry);
            if (USE_SHOOTER) {
                shooter.setFeeding(USE_STOPPER && stopper.isOpen());
                shooter.update(gamepad1, gamepad2, telemetry);
            }
            if (USE_TURRET) turret.update(gamepad2, telemetry);
            hood.update(gamepad2, telemetry);
            if (USE_FLOWER) flower.update(gamepad1, telemetry);
            telemetry.update();
        }

        if (USE_DRIVE) drive.stop();
        if (USE_SHOOTER) shooter.stop();
        if (USE_TURRET) turret.stop();
    }
}