package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class ShooterSubsystem {
    private DcMotor intake;
    private DcMotorEx shooter;
    private VoltageSensor voltageSensor;

    // ---- Voltage-compensated FF + P velocity controller (FTC Dashboard tunable) ----
    public static double MAX_TPS = 1982;            // Measure at 12.0V on robot (6000 RPM * 28 / 60 = 2800)
    public static double MAX_CLOSED_LOOP_FRAC = 0.88; // Leave >= 15% headroom for 11.5V + ball recovery
    public static double kS = 0.45;                   // Static friction voltage (V)
    public static double kV = 0.0061;                // Feedforward (V per tick/s) ~= (12.0 - kS) / MAX_TPS
    public static double kP_VEL = 0.012;              // Proportional recovery gain (V per tick/s error)
    public static double ENCODER_SIGN = 1.0;          // Flip to -1.0 only if measured velocity is negative
    public static double RAMP_TPS_PER_SEC = 5000.0;   // Ramp-up slew rate (ticks/s^2)
    public static double IDLE_FRACTION = 0.0;         // TeleOp idle speed as fraction of MAX_TPS

    // ---- Boost: full power while far below the target, for faster spin-up and recovery ----
    public static double BOOST_ERROR_TPS = 200.0;     // boost when slower than target by more than this
    public static double BOOST_POWER = 1.0;           // lower if the battery voltage sags too much

    // ---- RPM-gated feeding (hysteresis) ----
    public static double READY_ENTER_TOL = 0.06;
    public static double READY_EXIT_TOL = 0.10;     // Leave READY if error exceeds +/- 5.5%
    public static double READY_HOLD_SEC = 0.02;       // Must stay in enter band this long

    // ---- Voltage polling & encoder fault protection ----
    public static double VOLTAGE_POLL_SEC = 0.25;
    public static double ENCODER_FAULT_SEC = 0.35;
    public static double OPEN_LOOP_SPINUP_SEC = 1.0;

    private boolean shooterOn = false;
    public static double INTAKE_REF_VOLTAGE = 13.3;   // ideal voltage for transfer/intake motor power
    private boolean intakeOn = false;
    private boolean feeding = false;
    private boolean lastLB = false, lastRB = false;
    private boolean lastUp = false, lastDown = false;
    private boolean lastRight = false, lastLeft = false;

    private double shooterFraction = 0.75;  // dpad up/down, fraction of MAX_TPS
    private double intakePower = 0.75;
    private static final double STEP = 0.05;
    private static final double OUTTAKE_POWER = 0.5;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime spinupTimer = new ElapsedTime();
    private final ElapsedTime readyHoldTimer = new ElapsedTime();
    private final ElapsedTime encFaultTimer = new ElapsedTime();

    private double cachedVoltage = 12.5;
    private double cmdTarget = 0.0;         // ramped target sent to controller (ticks/s)
    private double desired = 0.0;           // steady-state target (ticks/s)
    private double measured = 0.0;          // encoder velocity (ticks/s)
    private double cmdPower = 0.0;          // [0, 1] power sent to motor
    private boolean ready = false;
    private boolean encoderFault = false;
    private double sentPower = Double.NaN;  // last value actually written to the hub
    private static final double WRITE_STEP = 0.005;  // smaller changes aren't worth a hub write

    // The P term jitters every loop, so without this the hub is written every loop
    private void writeFlywheel(double p) {
        boolean endPoint = (p == 0.0 || p == 1.0) && p != sentPower;
        if (Double.isNaN(sentPower) || endPoint || Math.abs(p - sentPower) >= WRITE_STEP) {
            shooter.setPower(p);
            sentPower = p;
        }
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private VoltageSensor findControlHubVoltageSensor(HardwareMap hw) {
        try {
            VoltageSensor ch = hw.get(VoltageSensor.class, "Control Hub");
            if (ch != null) return ch;
        } catch (IllegalArgumentException ignored) {
            // Fall back to iterating available voltage sensors
        }
        VoltageSensor fallback = null;
        for (VoltageSensor s : hw.voltageSensor) {
            fallback = s;
            double v = s.getVoltage();
            if (v > 6.0) return s;
        }
        return fallback;
    }

    public void init(HardwareMap hw) {
        intake = hw.get(DcMotor.class, "intake");
        initFlywheelOnly(hw);
    }

    /** Initialize only the flywheel + Control Hub voltage sensor (used by AutonBase). */
    public void initFlywheelOnly(HardwareMap hw) {
        shooter = hw.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setPower(0.0);
        sentPower = 0.0;

        voltageSensor = findControlHubVoltageSensor(hw);
        if (voltageSensor != null) {
            double v = voltageSensor.getVoltage();
            if (v > 6.0) cachedVoltage = v;
        }

        desired = 0.0;
        cmdTarget = 0.0;
        measured = 0.0;
        cmdPower = 0.0;
        ready = false;
        encoderFault = false;

        loopTimer.reset();
        voltageTimer.reset();
        spinupTimer.reset();
        readyHoldTimer.reset();
        encFaultTimer.reset();
    }

    public void setFeeding(boolean feeding) {
        this.feeding = feeding;
    }

    /** Set flywheel target in ticks/sec, clamped to MAX_CLOSED_LOOP_FRAC * MAX_TPS. */
    public void setTargetTps(double targetTps) {
        double maxClosedTps = MAX_CLOSED_LOOP_FRAC * MAX_TPS;
        double clamped = (targetTps <= 1.0) ? 0.0 : clamp(targetTps, 0.0, maxClosedTps);
        if (Math.abs(clamped - desired) > 25.0) {
            ready = false;
            readyHoldTimer.reset();
            if (clamped > desired + 25.0) {
                spinupTimer.reset();
            }
        }
        desired = clamped;
    }

    /** Set flywheel target as a fraction of MAX_TPS (capped at MAX_CLOSED_LOOP_FRAC). */
    public void setTargetFraction(double frac) {
        setTargetTps(clamp(frac, 0.0, MAX_CLOSED_LOOP_FRAC) * MAX_TPS);
    }

    /** Run one tick of voltage-compensated FF + P velocity control. */
    public void updateFlywheel() {
        double dt = clamp(loopTimer.seconds(), 1e-3, 0.1);
        loopTimer.reset();

        if (voltageSensor != null && voltageTimer.seconds() >= VOLTAGE_POLL_SEC) {
            double v = voltageSensor.getVoltage();
            if (v > 6.0) cachedVoltage = v;
            voltageTimer.reset();
        }

        measured = shooter.getVelocity() * ENCODER_SIGN;

        if (desired <= 1.0) {
            cmdTarget = 0.0;
            cmdPower = 0.0;
            ready = false;
            readyHoldTimer.reset();
            encFaultTimer.reset();
            writeFlywheel(0.0);
            return;
        }

        // Seed ramp from current coasting velocity to avoid dip on OFF->ON re-engage
        if (cmdTarget < desired && measured > cmdTarget) {
            cmdTarget = Math.min(desired, measured);
        }
        double maxStep = RAMP_TPS_PER_SEC * dt;
        if (cmdTarget < desired) {
            cmdTarget = Math.min(desired, cmdTarget + maxStep);
        } else {
            cmdTarget = Math.max(desired, cmdTarget - maxStep);
        }

        // Signed encoder fault detection (catches both unplugged=0 and inverted<0)
        if (measured > 100.0) {
            encoderFault = false;
            encFaultTimer.reset();
        } else if (cmdPower > 0.25 && measured < 25.0) {
            if (encFaultTimer.seconds() >= ENCODER_FAULT_SEC) {
                encoderFault = true;
            }
        } else {
            encFaultTimer.reset();
        }

        // Voltage-compensated FF + P (drop P term on encoder fault; clamp [0, 1] -> no reverse braking)
        double ffVolts = kS + kV * cmdTarget;
        double pVolts = encoderFault ? 0.0 : kP_VEL * (cmdTarget - measured);
        double vCmd = ffVolts + pVolts;
        cmdPower = clamp(vCmd / cachedVoltage, 0.0, 1.0);
        // Far below the real target: skip the ramp. Never with a bad encoder, which would look "far below" forever.
        if (!encoderFault && desired - measured > BOOST_ERROR_TPS) {
            cmdPower = BOOST_POWER;
            cmdTarget = desired;
        }
        writeFlywheel(cmdPower);

        // Hysteresis ready gate
        if (encoderFault) {
            ready = spinupTimer.seconds() >= OPEN_LOOP_SPINUP_SEC;
        } else {
            double relErr = Math.abs(measured - desired) / desired;
            if (!ready) {
                if (relErr <= READY_ENTER_TOL) {
                    if (readyHoldTimer.seconds() >= READY_HOLD_SEC) ready = true;
                } else {
                    readyHoldTimer.reset();
                }
            } else if (relErr > READY_EXIT_TOL) {
                ready = false;
                readyHoldTimer.reset();
            }
        }
    }

    public boolean isReadyToFeed() {
        return desired > 1.0 && ready;
    }

    public double compensateIntakePower(double power) {
        if (power == 0.0) return 0.0;
        return clamp(power * (INTAKE_REF_VOLTAGE / cachedVoltage), -1.0, 1.0);
    }

    public void addStatus(Telemetry telemetry) {
        String state = encoderFault ? "ENC_FAULT(FF)"
                : (desired > 1.0 ? (ready ? "READY" : "SPINNING") : "IDLE");
        telemetry.addData("FLYWHEEL", "%s  %.0f / %.0f tps  (%.0f%% @ %.2fV)",
                state, measured, desired, cmdPower * 100.0, cachedVoltage);
    }

    public double getShooterFraction() { return shooterFraction; }
    public double getTargetTps() { return desired; }
    public double getMeasuredTps() { return measured; }
    public double getIntakePower() { return intakePower; }
    public boolean isShooterOn() { return shooterOn; }

    // driver = gamepad1 (intake only), operator = gamepad2 (shooter + intake)
    public void update(Gamepad driver, Gamepad operator, Telemetry telemetry) {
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

        shooterFraction = clamp(shooterFraction, 0.0, MAX_CLOSED_LOOP_FRAC);
        intakePower = clamp(intakePower, 0.0, 1.0);

        // ---- Flywheel update ----
        setTargetFraction(shooterOn ? shooterFraction : IDLE_FRACTION);
        updateFlywheel();

        // ---- Intake: runs by itself while feeding, and pauses while the flywheel recovers ----
        boolean autoFeed = feeding && shooterOn;
        boolean pauseForRecovery = autoFeed && !isReadyToFeed();
        boolean runIntake = autoFeed ? !pauseForRecovery : intakeOn;
        double rawIntakeCmd = outtake ? -OUTTAKE_POWER : (runIntake ? intakePower : 0.0);
        double intakeCmd = compensateIntakePower(rawIntakeCmd);
        intake.setPower(intakeCmd);

        telemetry.addData("Shooter speed", "%.0f%% of max (cap %.0f%%)",
                shooterFraction * 100.0, MAX_CLOSED_LOOP_FRAC * 100.0);
        telemetry.addData("Intake", outtake ? "OUTTAKE"
                : (pauseForRecovery ? "WAITING RPM" : (runIntake ? "ON" : "off")));
        telemetry.addData("Intake power", "%.2f", intakePower);
    }

    public void stopFlywheel() {
        desired = 0.0;
        cmdTarget = 0.0;
        cmdPower = 0.0;
        ready = false;
        if (shooter != null) writeFlywheel(0.0);
    }

    public void stop() {
        if (intake != null) intake.setPower(0.0);
        stopFlywheel();
    }
}
