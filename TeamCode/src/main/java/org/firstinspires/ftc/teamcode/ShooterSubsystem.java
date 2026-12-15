package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class ShooterSubsystem {
    private DcMotor intake, shooter;
    private VoltageSensor battery;

    private boolean shooterOn = false;
    private boolean intakeOn = false;
    private boolean feeding = false;
    private boolean lastLB = false, lastRB = false;
    private boolean lastUp = false, lastDown = false;
    private boolean lastRight = false, lastLeft = false;

    private double shooterPower = 0.8;
    private double intakePower = 0.75;
    private double shooterCmd = 0;      // last power sent to the flywheel
    private static final double STEP = 0.05;
    private static final double REF_VOLTAGE = 12.5;  // battery reading when full
    private static final double IDLE_SCALE = 0.9;    // flywheel runs at 90% until a ball is feeding
    private static final double IDLE_POWER = 0.30;   // flywheel idle speed (20% to 40% works)
    private static final double OUTTAKE_POWER = 0.5; // reverse power for the outtake

    // Battery voltage is read this often instead of every loop
    private static final double VOLTAGE_READ_SECONDS = 0.25;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double voltage = REF_VOLTAGE;

    public void init(HardwareMap hw) {
        intake = hw.get(DcMotor.class, "intake");
        shooter = hw.get(DcMotor.class, "shooter");
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        battery = hw.voltageSensor.iterator().next();
        voltage = battery.getVoltage();   // one read at init
        voltageTimer.reset();
    }

    public void setFeeding(boolean feeding) {
        this.feeding = feeding;
    }

    // Call this first in the loop so the flywheel status is the top telemetry line
    public void addStatus(Telemetry telemetry) {
        telemetry.addData("FLYWHEEL", (shooterOn ? "SHOOTING " : "IDLE ") + String.format("%.0f%%", shooterCmd * 100));
    }

    // driver = gamepad1 (intake only), operator = gamepad2 (shooter + intake)
    public void update(Gamepad driver, Gamepad operator, Telemetry telemetry) {
        // ---- Shooter: operator only ----
        if (operator.left_bumper && !lastLB) shooterOn = !shooterOn;
        lastLB = operator.left_bumper;

        if (operator.dpad_up && !lastUp) shooterPower += STEP;
        if (operator.dpad_down && !lastDown) shooterPower -= STEP;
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

        shooterPower = Math.max(0, Math.min(1, shooterPower));
        intakePower = Math.max(0, Math.min(1, intakePower));

        intake.setPower(outtake ? -OUTTAKE_POWER : (intakeOn ? intakePower : 0.0));

        // Refresh the battery voltage only every VOLTAGE_READ_SECONDS
        if (voltageTimer.seconds() >= VOLTAGE_READ_SECONDS) {
            voltage = battery.getVoltage();
            voltageTimer.reset();
        }

        // Flywheel: shooting power when on, idle power when off (never fully stops)
        double scale = feeding ? 1.0 : IDLE_SCALE;
        double target = shooterOn ? shooterPower * scale : IDLE_POWER;
        shooterCmd = Math.min(1.0, target * REF_VOLTAGE / voltage);
        shooter.setPower(shooterCmd);

        telemetry.addData("Shooter power", "%.2f", shooterPower);
        telemetry.addData("Intake", outtake ? "OUTTAKE" : (intakeOn ? "ON" : "off"));
        telemetry.addData("Intake power", "%.2f", intakePower);
        telemetry.addData("Battery V", "%.2f", voltage);
    }

    public void stop() {
        intake.setPower(0);
        shooter.setPower(0);
    }
}