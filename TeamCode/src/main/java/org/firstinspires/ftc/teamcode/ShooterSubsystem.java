package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Config
public class ShooterSubsystem {
    private DcMotor intake;
    private DcMotorEx shooter;

    // ---- Flywheel velocity control ----
    public static boolean USE_CUSTOM_PIDF = true;   // false = the hub's default PIDF, true = the values below
    public static double kP = 12.0;        // used only when USE_CUSTOM_PIDF is true
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kF = 11.7;        // 32767 / MAX_TPS
    public static double MAX_TPS = 2800;   // free speed in ticks/sec: 6000 rpm x 28 ticks/rev / 60 (measure it)
    public static double RAMP_TPS_PER_SEC = 5000;  // how fast the target eases up and down (lower = gentler ramp)
    public static double IDLE_FRACTION = 0;     // idle speed as a fraction of MAX_TPS
    public static double READY_TOL = 0.03;         // "ready" when within 3% of the target

    private boolean shooterOn = false;
    private boolean intakeOn = false;
    private boolean lastLB = false, lastRB = false;
    private boolean lastUp = false, lastDown = false;
    private boolean lastRight = false, lastLeft = false;

    private double shooterFraction = 0.8;   // dpad up/down, fraction of MAX_TPS (keep it at or below about 0.9)
    private double intakePower = 0.75;
    private static final double STEP = 0.05;
    private static final double OUTTAKE_POWER = 0.5;

    private final ElapsedTime timer = new ElapsedTime();
    private double cmdTarget = 0;     // eased target actually sent to the motor, ticks/sec
    private double desired = 0;
    private double measured = 0;
    private boolean ready = false;
    private double appliedP = -1, appliedI = -1, appliedD = -1, appliedF = -1;
    private PIDFCoefficients defaults;

    public void init(HardwareMap hw) {
        intake = hw.get(DcMotor.class, "intake");
        shooter = hw.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        defaults = shooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);   // what the hub starts with
        applyPidf();
        timer.reset();
    }

    private void applyPidf() {
        if (!USE_CUSTOM_PIDF) return;   // leave the hub's defaults alone
        if (kP != appliedP || kI != appliedI || kD != appliedD || kF != appliedF) {
            shooter.setVelocityPIDFCoefficients(kP, kI, kD, kF);
            appliedP = kP; appliedI = kI; appliedD = kD; appliedF = kF;
        }
    }

    // Kept so RobotTeleOp still compiles. Closed-loop control no longer needs it.
    public void setFeeding(boolean feeding) { }

    public void addStatus(Telemetry telemetry) {
        telemetry.addData("FLYWHEEL", "%s  %.0f / %.0f ticks/s  %s",
                shooterOn ? "SHOOTING" : "IDLE", measured, desired, ready ? "READY" : "");
    }

    public double getShooterFraction() { return shooterFraction; }
    public double getTargetTps() { return desired; }
    public double getMeasuredTps() { return measured; }
    public double getIntakePower() { return intakePower; }
    public boolean isShooterOn() { return shooterOn; }


    // driver = gamepad1 (intake only), operator = gamepad2 (shooter + intake)
    public void update(Gamepad driver, Gamepad operator, Telemetry telemetry) {
        double dt = Math.min(timer.seconds(), 0.1);
        timer.reset();

        // ---- Shooter: operator only ----
        if (operator.left_bumper && !lastLB) shooterOn = !shooterOn;
        lastLB = operator.left_bumper;

        if (operator.dpad_up && !lastUp) shooterFraction += STEP;
        if (operator.dpad_down && !lastDown) shooterFraction -= STEP;
        lastUp = operator.dpad_up;
        lastDown = operator.dpad_down;

        // ---- Intake: either controller ----
        boolean rb = driver.right_bumper || operator.right_bumper;
        if (rb && !lastRB) intakeOn = !intakeOn;
        lastRB = rb;

        boolean outtake = driver.x || operator.x;   // held = reverse

        boolean right = driver.dpad_right || operator.dpad_right;
        boolean left = driver.dpad_left || operator.dpad_left;
        if (right && !lastRight) intakePower += STEP;
        if (left && !lastLeft) intakePower -= STEP;
        lastRight = right;
        lastLeft = left;

        shooterFraction = Math.max(0, Math.min(1, shooterFraction));
        intakePower = Math.max(0, Math.min(1, intakePower));

        intake.setPower(outtake ? -OUTTAKE_POWER : (intakeOn ? intakePower : 0.0));

        // ---- Flywheel: eased velocity target, held by the hub's PIDF ----
        applyPidf();
        desired = (shooterOn ? shooterFraction : IDLE_FRACTION) * MAX_TPS;
        double maxStep = RAMP_TPS_PER_SEC * dt;
        if (cmdTarget < desired) cmdTarget = Math.min(desired, cmdTarget + maxStep);
        else cmdTarget = Math.max(desired, cmdTarget - maxStep);
        shooter.setVelocity(cmdTarget);

        measured = shooter.getVelocity();
        ready = shooterOn && Math.abs(measured - desired) <= READY_TOL * desired;

        telemetry.addData("Shooter speed", "%.0f%% of max", shooterFraction * 100);
        telemetry.addData("PIDF in use", USE_CUSTOM_PIDF ? "CUSTOM" : "HUB DEFAULT");
        telemetry.addData("Default PIDF", "P %.2f  I %.2f  D %.2f  F %.2f", defaults.p, defaults.i, defaults.d, defaults.f);
        telemetry.addData("Intake", outtake ? "OUTTAKE" : (intakeOn ? "ON" : "off"));
        telemetry.addData("Intake power", "%.2f", intakePower);
    }

    public void stop() {
        intake.setPower(0);
        shooter.setPower(0);
    }
}