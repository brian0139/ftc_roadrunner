package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
//import com.qualcomm.robotcore.hardware.LynxModule;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

public class OdoTurretSubsystem {
    private CRServo turretL, turretR;
    private AnalogInput feedback;
    private ThreeDeadWheelLocalizer localizer;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime stallTimer = new ElapsedTime();

    // ---- 180 degree window (turret angle: 0 = front, + = left, 180 = back) ----
    // {0, 180}  = front to back through the LEFT side.   {-180, 0} = front to back through the RIGHT side.
    private static final double WINDOW_MIN_DEG = 0;
    private static final double WINDOW_MAX_DEG = 180;

    // ---- Calibrate these ----
    private static final double DEFAULT_FORWARD_DEG = 0;   // used only if nothing has been saved yet
    private static final double ANALOG_SIGN = 1;           // flip to -1 if turning the turret LEFT lowers "Turret angle"
    private static final double TURRET_PER_SERVO = 30.0 / 40.0; // turret degrees per servo degree (measure it)
    private static final double POWER_SIGN = 1;            // flip to -1 if the turret runs away from its target
    private static final double TURN_SIGN = 1;             // right trigger = turn right
    private static final double INIT_MARGIN_SERVO_DEG = 30; // how far past a window end the turret may sit at init
    private static final DcMotorSimple.Direction DIR_L = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction DIR_R = DcMotorSimple.Direction.FORWARD;

    // ---- Controller ----
    private static final double KP = 0.02;                 // power per degree of error
    private static final double KD = 0.0008;               // power per (degree/second)
    private static final double MIN_POWER = 0.06;
    private static final double NEAR_MAX_POWER = 0.35;     // cap for fine tracking
    private static final double FAR_MAX_POWER = 0.8;       // cap for the big swing between front and back
    private static final double FAR_ERR_DEG = 40;          // beyond this error the fast cap applies
    private static final double DEADBAND_DEG = 1.0;
    private static final double MANUAL_MAX_POWER = 0.4;
    private static final double DEADZONE = 0.05;

    // Turret pivot offset from the robot's tracking center, inches (+x forward, +y left)
    private static final double TURRET_OFFSET_X = 0;
    private static final double TURRET_OFFSET_Y = 0;

    // Basket aim points in field inches. ESTIMATED from the field image: measure and correct them.
    private static final double[][] RED_BASKETS = {{11, -13}, {-16, -13}};
    private static final double[][] BLUE_BASKETS = {{-11, 13}, {16, 13}};

    // Pose BACK resets to (use a spot you can place the robot repeatably)
    private static final Pose2d RED_RESET = new Pose2d(72 - 15.5 / 2, -23, Math.toRadians(180));
    private static final Pose2d BLUE_RESET = new Pose2d(-(72 - 15.5 / 2), 23, Math.toRadians(0));

    // ---- State ----
    private final File forwardFile = AppUtil.getInstance().getSettingsFile("turret_forward.txt");
    private double forwardDeg = DEFAULT_FORWARD_DEG;
    private double servoRel;                 // unwrapped servo angle relative to forward, degrees
    private double lastRaw;
    private double turretDeg, lastTurretDeg, omegaF = 0;
    private double holdTarget = 0;
    private boolean autoAim = false, blue = false, feedbackLost = false;
    private int basket = 0;
    private boolean lastA = false, lastY = false, lastBack = false, lastZero = false;
    private double stallRefDeg = 0;
    private double lastPower = 9;            // only write to the hub when the power changes

    private static double wrap180(double a) {
        while (a > 180) a -= 360;
        while (a <= -180) a += 360;
        return a;
    }

    private double readRawDeg() {
        return feedback.getVoltage() / feedback.getMaxVoltage() * 360.0;
    }

    private void setPower(double p) {
        if (Math.abs(p - lastPower) > 0.005) {
            turretL.setPower(p);
            turretR.setPower(p);
            lastPower = p;
        }
    }

    public void init(HardwareMap hw) {
        for (LynxModule m : hw.getAll(LynxModule.class)) {
            m.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        turretL = hw.get(CRServo.class, "turretL");
        turretR = hw.get(CRServo.class, "turretR");
        turretL.setDirection(DIR_L);
        turretR.setDirection(DIR_R);
        feedback = hw.get(AnalogInput.class, "turretPos");

        localizer = new ThreeDeadWheelLocalizer(hw, MecanumDrive.PARAMS.inPerTick, PoseStorage.pose);

        // Load the saved "straight forward" reading
        try {
            if (forwardFile.exists()) {
                forwardDeg = Double.parseDouble(ReadWriteFile.readFile(forwardFile).trim());
            }
        } catch (Exception e) {
            forwardDeg = DEFAULT_FORWARD_DEG;
        }

        // Initial turret angle. The window is under one servo turn, so the angle is unambiguous:
        // place the reading in the turn that holds the window (plus a margin on the low side).
        double raw = readRawDeg();
        double rel0 = ANALOG_SIGN * (raw - forwardDeg);
        double minServo = WINDOW_MIN_DEG / TURRET_PER_SERVO - INIT_MARGIN_SERVO_DEG;
        while (rel0 < minServo) rel0 += 360;
        while (rel0 >= minServo + 360) rel0 -= 360;
        servoRel = rel0;
        lastRaw = raw;
        turretDeg = servoRel * TURRET_PER_SERVO;
        lastTurretDeg = turretDeg;
        holdTarget = turretDeg;
        stallRefDeg = turretDeg;

        setPower(0);
        timer.reset();
        stallTimer.reset();
    }

    public void setAlliance(boolean blueAlliance) {
        blue = blueAlliance;
        basket = 0;
    }

    public void update(Gamepad gamepad, Telemetry telemetry) {
        double dt = Math.min(Math.max(timer.seconds(), 1e-3), 0.1);
        timer.reset();

        // ---- Measure the turret angle (counts any wrap past 3.3 V) ----
        double raw = readRawDeg();
        servoRel += ANALOG_SIGN * wrap180(raw - lastRaw);
        lastRaw = raw;
        turretDeg = servoRel * TURRET_PER_SERVO;
        omegaF = 0.7 * omegaF + 0.3 * ((turretDeg - lastTurretDeg) / dt);
        lastTurretDeg = turretDeg;

        // Click BOTH sticks (gamepad2) with the turret pointing straight forward to save that as 0 degrees
        boolean zeroCombo = gamepad.left_stick_button && gamepad.right_stick_button;
        if (zeroCombo && !lastZero) {
            forwardDeg = raw;
            servoRel = 0;
            turretDeg = 0;
            lastTurretDeg = 0;
            omegaF = 0;
            holdTarget = 0;
            stallRefDeg = 0;
            feedbackLost = false;
            ReadWriteFile.writeFile(forwardFile, String.valueOf(forwardDeg));
        }
        lastZero = zeroCombo;

        // ---- Pose and buttons ----
        localizer.update();
        if (gamepad.back && !lastBack) {
            localizer.setPose(blue ? BLUE_RESET : RED_RESET);
            feedbackLost = false;   // BACK also clears a feedback fault
        }
        lastBack = gamepad.back;
        if (gamepad.y && !lastY) basket = 1 - basket;
        lastY = gamepad.y;
        if (gamepad.a && !lastA) autoAim = !autoAim;
        lastA = gamepad.a;

        Pose2d pose = localizer.getPose();
        double h = pose.heading.toDouble();
        double tx = pose.position.x + TURRET_OFFSET_X * Math.cos(h) - TURRET_OFFSET_Y * Math.sin(h);
        double ty = pose.position.y + TURRET_OFFSET_X * Math.sin(h) + TURRET_OFFSET_Y * Math.cos(h);

        double[] b = (blue ? BLUE_BASKETS : RED_BASKETS)[basket];
        // The basket's direction relative to the robot's heading; + means it is to the robot's left
        double desired = Math.toDegrees(Math.atan2(
                Math.sin(Math.atan2(b[1] - ty, b[0] - tx) - h),
                Math.cos(Math.atan2(b[1] - ty, b[0] - tx) - h)));

        // Inside the window: aim at it. Outside: go to whichever end (front or back) is closer in angle.
        double best = Double.NaN;
        for (int k = -1; k <= 1; k++) {
            double c = desired + 360.0 * k;
            if (c >= WINDOW_MIN_DEG && c <= WINDOW_MAX_DEG) { best = c; break; }
        }
        boolean reachable = !Double.isNaN(best);
        String edge = "";
        if (!reachable) {
            double dLo = Math.abs(wrap180(desired - WINDOW_MIN_DEG));
            double dHi = Math.abs(wrap180(desired - WINDOW_MAX_DEG));
            boolean useLo = dLo <= dHi;
            best = useLo ? WINDOW_MIN_DEG : WINDOW_MAX_DEG;
            edge = (Math.abs(best) < 90) ? "FRONT" : "BACK";
        }

        // ---- Decide what to do (cmd is positive = turn left, in turret-angle terms) ----
        double manual = gamepad.right_trigger - gamepad.left_trigger;
        double cmd;

        if (Math.abs(manual) >= DEADZONE) {
            // manual override: ignore auto-aim, reset holdTarget
            cmd = -manual * TURN_SIGN * MANUAL_MAX_POWER;
            holdTarget = turretDeg;
        } else {
            if (autoAim && !feedbackLost) {
                // compute desiredSigned = desired (already signed)
                holdTarget = desired; // set target to the signed angle
                double err = desired - turretDeg;
                // wrap error to shortest rotation (‑180 … +180)
                double errWrapped = ((desired - turretDeg) + 180) % 360 - 180;

                if (Math.abs(errWrapped) < DEADBAND_DEG) {
                    cmd = 0;
                } else {
                    cmd = KP * errWrapped - KD * omegaF;
                    double cap = Math.abs(errWrapped) > FAR_ERR_DEG ? FAR_MAX_POWER : NEAR_MAX_POWER;
                    cmd = Math.max(-cap, Math.min(cap, cmd));
                }
            } else {
                // manual mode or no auto-aim: keep previous holdTarget (or 0)
                // manual override already set holdTarget = turretDeg, so cmd stays as computed above
                // if we are not in auto‑aim we simply keep cmd = 0 (no command)
                cmd = 0;
            }
        }

        // ---- Window limits: never drive past the front or back end ----
        // Use absolute values to respect both sides of the window
        if (Math.abs(turretDeg) >= WINDOW_MAX_DEG && cmd > 0) cmd = 0;
        if (Math.abs(turretDeg) <= WINDOW_MIN_DEG && cmd < 0) cmd = 0;

        // ---- Feedback fault: commanded hard but the angle isn't changing ----
        if (Math.abs(cmd) <= 0.25 || Math.abs(turretDeg - stallRefDeg) > 1.0) {
            stallRefDeg = turretDeg;
            stallTimer.reset();
        }
        if (stallTimer.seconds() > 0.6) feedbackLost = true;
        if (feedbackLost) cmd = 0;

        setPower(cmd * POWER_SIGN);

        // telemetry (unchanged)
        String status = feedbackLost ? "FEEDBACK LOST (press BACK)"
                : (autoAim ? (reachable ? "ON" : "ON (basket off the window, going " + edge + ")") : "off");
        telemetry.addData("Auto-aim", status);
        telemetry.addData("Basket", (blue ? "BLUE #" : "RED #") + basket);
        telemetry.addData("Turret angle", "%.1f deg (target %.1f) window [%.0f, %.0f]",
                turretDeg, holdTarget, WINDOW_MIN_DEG, WINDOW_MAX_DEG);
        telemetry.addData("Analog raw", "%.1f deg  (%.3f V)", raw, feedback.getVoltage());
        telemetry.addData("Saved forward", "%.1f deg (click both sticks to set)", forwardDeg);
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f", pose.position.x, pose.position.y, Math.toDegrees(h));
        telemetry.addData("Pose source", PoseStorage.fromAuton ? "auton" : "DEFAULT: press BACK to set");
    }

    public void stop() {
        setPower(0);
        PoseStorage.turretDeg = turretDeg;
        PoseStorage.turretValid = true;
    }
}