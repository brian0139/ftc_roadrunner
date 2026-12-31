package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.io.File;

@Config
public class TurretSubsystem {
    private double rawDistIn = Double.NaN;
    private double distanceIn = Double.NaN;
    private final ElapsedTime lastTagTimer = new ElapsedTime();
    private CRServo turretL, turretR;
    private AnalogInput feedback;
    private Limelight3A limelight;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime stallTimer = new ElapsedTime();
    private final ElapsedTime goalTimer = new ElapsedTime();

    // ---- Calibrate these ----
    private static final double DEFAULT_FORWARD_DEG = 0;   // used only if nothing has been saved yet
    private static final double ANALOG_SIGN = -1;           // flip to -1 if turning the turret LEFT lowers "Turret angle"
    private static final double TURRET_PER_SERVO = 0.375; // turret degrees per servo degree (measured: 90 real degrees read 180 at 0.75)
    private static final double POWER_SIGN = -1;            // flip to -1 if the turret runs away from its target (also affects the triggers)
    private static final double TURN_SIGN = 1;             // right trigger = turn right
    private static final double LL_SIGN = -1;              // Limelight tracking direction. Flip if it turns away from the tag.
    private static final DcMotorSimple.Direction DIR_L = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction DIR_R = DcMotorSimple.Direction.FORWARD;

    // ---- Cable limit ----
    private static final double LIMIT_DEG = 190;           // soft limit each way. Must stay above 180 for the swing to fit.

    // ---- Aiming gains (tune live in FTC Dashboard) ----
    public static double AIM_KP = 0.015;          // power per degree from the goal (lower if it overswings)
    public static double AIM_KD = 0.001;          // brakes as it approaches (raise a little if it overswings)
    public static double RATE_FILTER_SEC = 0.05;  // smooths the speed reading D uses (raise if it buzzes, lower if it overswings)
    public static double TURN_FF = 0.003;         // counter-turns as the robot turns (raise if it lags, lower if it leads)
    public static double HEADING_SIGN = 1;        // -1 if the turret turns WITH the robot; 0 turns this off
    public static double AIM_DEADBAND_DEG = 1.25; // stops inside this error
    public static double AIM_RESTART_DEG = 3.0;   // once stopped, stays still until the error passes this (raise if it still jitters)
    public static double AIM_MIN_POWER = 0.04;    // overcomes the servo's deadzone (lower if it buzzes back and forth)
    public static double AIM_MAX_POWER = 0.5;     // normal tracking limit
    public static double SWING_POWER = 0.9;       // used for the long way around at a cable limit
    public static double EXTRA_CAMERA_DELAY_SEC = 0.02;  // delay the camera doesn't report
    public static double HOLD_GOAL_SEC = 1.0;     // keep pointing at the last goal this long without a tag

    // ---- Limelight tracking ----
    // Index 0 = audience side, index 1 = side opposite the audience
    private static final int[][] RED_CLUSTERS = {{34, 37}, {30, 33}};
    private static final int[][] BLUE_CLUSTERS = {{38, 41}, {42, 45}};
    private static final int PIPELINE = 0;

    // ---- Aiming from the sides: official BioBuzz cluster layout (FTC SDK 12.0) ----
    // Where each tag sits along its row, in inches from the middle, in ID order (e.g. 34, 35, 36, 37)
    private static final double[] TAG_ROW_IN = {-6.5, -2.75, 2.75, 6.5};
    // How far the opening's center is behind the tag row, measured flat. Depends on the CELL's tilt: TUNE from the side.
    private static final double OPENING_DEPTH_IN = 3.5;
    private static final double ROW_DIR_MEMORY_SEC = 0.5;  // how long a measured row direction stays usable
    private static final double TARGET_OFFSET_DEG = 0;     // aim offset if the camera isn't lined up with the shooter
    private static final double MANUAL_MAX_POWER = 0.4;
    private static final double DEADZONE = 0.05;

    // ---- State ----
    private final ElapsedTime rowDirTimer = new ElapsedTime();
    private double rowDirX = Double.NaN, rowDirZ = Double.NaN;  // flat direction of the tag row, low ID -> high ID
    private boolean openingAim = false;                          // true when tx points at the opening, not the tags
    private final File forwardFile = AppUtil.getInstance().getSettingsFile("turret_forward.txt");
    private double forwardDeg = DEFAULT_FORWARD_DEG;
    private double servoRel;                 // unwrapped servo angle relative to forward, degrees
    private double lastRaw;
    private double turretDeg;
    private boolean autoAim = false, blue = false, feedbackLost = false;

    // Where the target is, as turret angle + robot heading, so it stays put when the robot turns
    private double goalDeg = Double.NaN;
    private LLResult frame;                   // camera result used by the last readTx
    private long lastStamp = 0;
    private boolean settled = false;          // stopped on target
    private int jumpFrames = 0;               // camera frames in a row that disagree with the goal
    private double headingDeg = 0, lastHeadingRad = Double.NaN;
    private double robotRate = 0, turretRate = 0, lastTurretDeg = 0;
    private static final int HISTORY = 200;
    private final double[] histTime = new double[HISTORY], histDeg = new double[HISTORY];
    private int histNext = 0, histCount = 0;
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
    public double getDistanceIn() { return distanceIn; }

    public void init(HardwareMap hw) {
        for (LynxModule m : hw.getAll(LynxModule.class)) {
            m.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        turretL = hw.get(CRServo.class, "turretL");
        turretR = hw.get(CRServo.class, "turretR");
        turretL.setDirection(DIR_L);
        turretR.setDirection(DIR_R);
        feedback = hw.get(AnalogInput.class, "turretPos");

        limelight = hw.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(PIPELINE);
        limelight.setPollRateHz(50);
        limelight.start();

        // Load the saved "straight forward" reading
        try {
            if (forwardFile.exists()) {
                forwardDeg = Double.parseDouble(ReadWriteFile.readFile(forwardFile).trim());
            }
        } catch (Exception e) {
            forwardDeg = DEFAULT_FORWARD_DEG;
        }

        // Initial turret angle. One analog sweep covers 135 turret degrees, so pick the turn closest to where
        // the turret was last (saved from the previous OpMode), or closest to forward if nothing was saved.
        double raw = readRawDeg();
        double rel0 = wrap180(ANALOG_SIGN * (raw - forwardDeg));
        double est = PoseStorage.turretValid ? PoseStorage.turretDeg / TURRET_PER_SERVO : 0;
        rel0 += 360.0 * Math.round((est - rel0) / 360.0);
        // A remembered angle past the cable limit can't be right: ignore it
        if (Math.abs(rel0 * TURRET_PER_SERVO) > LIMIT_DEG) rel0 = wrap180(rel0);
        servoRel = rel0;
        lastRaw = raw;
        turretDeg = servoRel * TURRET_PER_SERVO;
        stallRefDeg = turretDeg;

        setPower(0);
        lastTurretDeg = turretDeg;
        timer.reset();
        stallTimer.reset();
    }

    public void setAlliance(boolean blueAlliance) {
        blue = blueAlliance;
        basket = 0;
        rowDirX = Double.NaN;
    }

    private Double readTx(int minId, int maxId, int[] countOut) {
        rawDistIn = Double.NaN;
        openingAim = false;
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return null;
        frame = result;
        double sum = 0, dsum = 0;
        int count = 0, n = 0;
        double[] row = new double[4], x = new double[4], y = new double[4], z = new double[4];
        for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
            int id = f.getFiducialId();
            if (id >= minId && id <= maxId) {
                sum += f.getTargetXDegrees();
                count++;
                if (n < 4 && f.getTargetPoseCameraSpace() != null
                        && f.getTargetPoseCameraSpace().getPosition() != null) {
                    Position pos = f.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
                    if (pos.z <= 0) continue;   // no real 3D pose for this tag
                    row[n] = TAG_ROW_IN[id - minId];
                    x[n] = pos.x;               // camera space: x right, y down, z forward
                    y[n] = pos.y;
                    z[n] = pos.z;
                    dsum += Math.sqrt(pos.x * pos.x + pos.y * pos.y + pos.z * pos.z);
                    n++;
                }
            }
        }
        countOut[0] = count;
        if (n > 0) rawDistIn = dsum / n;
        if (count == 0) return null;

        // Row direction from the two visible tags that are farthest apart
        int lo = 0, hi = 0;
        for (int i = 1; i < n; i++) {
            if (row[i] < row[lo]) lo = i;
            if (row[i] > row[hi]) hi = i;
        }
        if (n >= 2 && row[hi] > row[lo]) {
            double dx = x[hi] - x[lo], dy = y[hi] - y[lo], dz = z[hi] - z[lo];
            double expected = row[hi] - row[lo];
            // Only trust it if the measured spacing matches the real sticker
            if (Math.abs(Math.sqrt(dx * dx + dy * dy + dz * dz) - expected) < 0.3 * expected) {
                // The row is level, so a tilted camera only splits its depth part between y and z
                double flatZ = Math.copySign(Math.hypot(dy, dz), dz);
                double len = Math.hypot(dx, flatZ);
                rowDirX = dx / len;
                rowDirZ = flatZ / len;
                rowDirTimer.reset();
            }
        }

        if (n == 0) return sum / count;   // no 3D pose: plain tag average

        double ux = rowDirX, uz = rowDirZ;
        if (Double.isNaN(ux) || rowDirTimer.seconds() > ROW_DIR_MEMORY_SEC) {
            // Only one tag and no recent direction: use its ID offset, assuming the row faces the camera
            double len = Math.hypot(x[0], z[0]);
            ux = z[0] / len;
            uz = -x[0] / len;
        }

        // Middle of the row (correct even if only the tags on one side are visible), then step back to the opening
        double cx = 0, cz = 0;
        for (int i = 0; i < n; i++) {
            cx += x[i] - row[i] * ux;
            cz += z[i] - row[i] * uz;
        }
        cx = cx / n - uz * OPENING_DEPTH_IN;
        cz = cz / n + ux * OPENING_DEPTH_IN;
        openingAim = true;
        return Math.toDegrees(Math.atan2(cx, cz));
    }

    // Where the turret was pointing (turret angle + robot heading) when a camera frame was taken
    private double pointingAt(double time, double fallback) {
        double result = fallback;
        for (int k = 1; k <= histCount; k++) {
            int i = (histNext - k + HISTORY) % HISTORY;
            result = histDeg[i];
            if (histTime[i] <= time) break;
        }
        return result;
    }

    public void update(Gamepad gamepad, Telemetry telemetry) {
        update(gamepad, 0, telemetry);
    }

    /** headingRad: robot heading from odometry, counterclockwise positive. */
    public void update(Gamepad gamepad, double headingRad, Telemetry telemetry) {
        double dt = Math.min(Math.max(timer.seconds(), 1e-3), 0.1);
        timer.reset();

        // ---- Measure the turret angle (counts every wrap past 3.3 V) ----
        double rawV = feedback.getVoltage();
        double raw = rawV / feedback.getMaxVoltage() * 360.0;
        servoRel += ANALOG_SIGN * wrap180(raw - lastRaw);
        lastRaw = raw;
        turretDeg = servoRel * TURRET_PER_SERVO;

        // Click BOTH sticks (gamepad2) with the turret pointing straight forward to save that as 0 degrees
        boolean zeroCombo = gamepad.left_stick_button && gamepad.right_stick_button;
        if (zeroCombo && !lastZero) {
            forwardDeg = raw;
            servoRel = 0;
            turretDeg = 0;
            stallRefDeg = 0;
            feedbackLost = false;
            goalDeg = Double.NaN;
            histCount = 0;
            lastTurretDeg = 0;
            ReadWriteFile.writeFile(forwardFile, String.valueOf(forwardDeg));
        }
        lastZero = zeroCombo;

        // ---- Buttons ----
        if (gamepad.y && !lastY) {
            basket = 1 - basket;
            rowDirX = Double.NaN;   // the other CELL's row points a different way
            goalDeg = Double.NaN;
        }
        lastY = gamepad.y;
        if (gamepad.a && !lastA) {
            autoAim = !autoAim;
            goalDeg = Double.NaN;
        }
        lastA = gamepad.a;
        if (gamepad.back && !lastBack) feedbackLost = false;
        lastBack = gamepad.back;

        // ---- Limelight ----
        int[] range = (blue ? BLUE_CLUSTERS : RED_CLUSTERS)[basket];
        int[] countOut = {0};
        Double tx = readTx(range[0], range[1], countOut);
        if (!Double.isNaN(rawDistIn)) {
            distanceIn = Double.isNaN(distanceIn) ? rawDistIn : 0.8 * distanceIn + 0.2 * rawDistIn;
            lastTagTimer.reset();
        } else if (lastTagTimer.seconds() > 0.5) {
            distanceIn = Double.NaN;   // no tag for half a second
        }

        double manual = gamepad.right_trigger - gamepad.left_trigger;
        boolean manualActive = Math.abs(manual) >= DEADZONE;

        // ---- How fast the robot and turret are turning ----
        if (Double.isNaN(lastHeadingRad)) lastHeadingRad = headingRad;
        double headingStep = wrap180(Math.toDegrees(headingRad - lastHeadingRad)) * HEADING_SIGN;
        lastHeadingRad = headingRad;
        headingDeg += headingStep;
        // Smoothed over a fixed time, so sensor flicker doesn't look like movement when the loop is fast
        double blend = dt / (RATE_FILTER_SEC + dt);
        robotRate += blend * (headingStep / dt - robotRate);
        turretRate += blend * ((turretDeg - lastTurretDeg) / dt - turretRate);
        lastTurretDeg = turretDeg;

        double now = System.nanoTime() / 1e9;
        double pointing = turretDeg + headingDeg;
        histTime[histNext] = now;
        histDeg[histNext] = pointing;
        histNext = (histNext + 1) % HISTORY;
        histCount = Math.min(histCount + 1, HISTORY);

        // ---- New camera frame: work out the goal from where the turret pointed when the picture was taken ----
        if (autoAim && tx != null && frame.getControlHubTimeStamp() != lastStamp) {
            lastStamp = frame.getControlHubTimeStamp();
            double age = (frame.getCaptureLatency() + frame.getTargetingLatency() + frame.getStaleness()) / 1000.0
                    + EXTRA_CAMERA_DELAY_SEC;
            double error = (tx - TARGET_OFFSET_DEG) * LL_SIGN;   // positive = turn right
            double seen = pointingAt(now - age, pointing) - error;
            double change = Math.abs(seen - goalDeg);
            if (Double.isNaN(goalDeg)) {
                goalDeg = seen;
                settled = false;
                jumpFrames = 0;
            } else if (change > 4) {
                // One odd frame is ignored; a real move shows up in 4 frames in a row
                if (++jumpFrames >= 4) {
                    goalDeg = seen;
                    jumpFrames = 0;
                }
            } else {
                // The smaller the change, the more it is smoothed: small ones are mostly camera noise
                jumpFrames = 0;
                goalDeg += (0.12 + 0.38 * change / 4) * (seen - goalDeg);
            }
            goalTimer.reset();
        }
        if (goalTimer.seconds() > HOLD_GOAL_SEC) goalDeg = Double.NaN;

        // cmd is in turret-angle terms: positive = turn left (turret angle goes up)
        double cmd = 0;
        boolean tracking = false;

        if (manualActive) {
            cmd = -manual * TURN_SIGN * MANUAL_MAX_POWER;
            goalDeg = Double.NaN;
        } else if (autoAim && !feedbackLost && !Double.isNaN(goalDeg)
                && Math.abs(turretDeg) <= LIMIT_DEG + 15) {   // past this the angle is wrong: don't chase it
            tracking = true;
            // Goal past a cable limit: go to the same direction the other way around
            while (goalDeg - headingDeg > LIMIT_DEG) goalDeg -= 360;
            while (goalDeg - headingDeg < -LIMIT_DEG) goalDeg += 360;
            double err = goalDeg - pointing;

            double rate = turretRate + robotRate;   // how fast the aim is swinging
            // Stop on target, and stay stopped until the error is clearly real (keeps gear slop from causing jitter)
            if (Math.abs(err) < AIM_DEADBAND_DEG && Math.abs(rate) < 20) settled = true;
            else if (Math.abs(err) > AIM_RESTART_DEG) settled = false;

            if (!settled) {
                cmd = AIM_KP * err;
                // Minimum push only to get it moving, never while it is already coasting in
                if (Math.abs(err) > AIM_DEADBAND_DEG && Math.abs(rate) < 15 && Math.abs(cmd) < AIM_MIN_POWER) {
                    cmd = Math.signum(err) * AIM_MIN_POWER;
                }
                cmd -= AIM_KD * rate;
            }
            if (Math.abs(robotRate) > 5) cmd -= TURN_FF * robotRate;   // ignore odometry noise when parked
            double limit = Math.abs(err) > 90 ? SWING_POWER : AIM_MAX_POWER;
            cmd = Math.max(-limit, Math.min(limit, cmd));
        }

        // ---- Cable limits: never drive further out ----
        if (turretDeg >= LIMIT_DEG && cmd > 0) cmd = 0;
        if (turretDeg <= -LIMIT_DEG && cmd < 0) cmd = 0;

        // ---- Feedback fault: commanded hard but the angle isn't changing ----
        if (Math.abs(cmd) <= 0.25 || Math.abs(turretDeg - stallRefDeg) > 1.0) {
            stallRefDeg = turretDeg;
            stallTimer.reset();
        }
        if (stallTimer.seconds() > 0.6) feedbackLost = true;
        if (feedbackLost) cmd = 0;

        setPower(cmd * POWER_SIGN);

        String status = Math.abs(turretDeg) > LIMIT_DEG + 15 ? "BAD ANGLE: face forward, click both sticks"
                : feedbackLost ? "FEEDBACK LOST (press BACK)"
                : !autoAim ? "off"
                  : !tracking ? "ON (no tag)"
                    : goalTimer.seconds() > 0.2 ? "HOLDING (tag lost)" : "TRACKING";
        telemetry.addData("Auto-aim", status);
        telemetry.addData("Target", (blue ? "BLUE " : "RED ") + range[0] + "-" + range[1]);
        telemetry.addData("Tags seen / tx", "%d / %s", countOut[0], tx == null ? "none" : String.format("%.2f", tx));
        telemetry.addData("Aim point", tx == null ? "none" : (openingAim ? "opening center" : "tag average"));
        telemetry.addData("Turret angle", "%.1f deg (limit +/-%.0f)", turretDeg, LIMIT_DEG);
        telemetry.addData("Analog raw", "%.1f deg  (%.3f V)", raw, rawV);
        telemetry.addData("Saved forward", "%.1f deg (click both sticks to set)", forwardDeg);
    }

    public void stop() {
        setPower(0);
        limelight.stop();
        PoseStorage.turretDeg = turretDeg;
        PoseStorage.turretValid = true;
    }
}