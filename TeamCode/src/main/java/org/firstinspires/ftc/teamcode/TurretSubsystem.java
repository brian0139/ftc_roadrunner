package org.firstinspires.ftc.teamcode;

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

public class TurretSubsystem {
    private double rawDistIn = Double.NaN;
    private double distanceIn = Double.NaN;
    private final ElapsedTime lastTagTimer = new ElapsedTime();
    private CRServo turretL, turretR;
    private AnalogInput feedback;
    private Limelight3A limelight;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime stallTimer = new ElapsedTime();
    private final ElapsedTime unwindTimer = new ElapsedTime();
    private final ElapsedTime guardTimer = new ElapsedTime();

    // ---- Calibrate these ----
    private static final double DEFAULT_FORWARD_DEG = 0;   // used only if nothing has been saved yet
    private static final double ANALOG_SIGN = 1;           // flip to -1 if turning the turret LEFT lowers "Turret angle"
    private static final double TURRET_PER_SERVO = 30.0 / 40.0; // turret degrees per servo degree (measure it)
    private static final double POWER_SIGN = -1;            // flip to -1 if the turret runs away from its target (also affects the triggers)
    private static final double TURN_SIGN = 1;             // right trigger = turn right
    private static final double LL_SIGN = -1;              // Limelight tracking direction. Flip if it turns away from the tag.
    private static final DcMotorSimple.Direction DIR_L = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction DIR_R = DcMotorSimple.Direction.FORWARD;

    // ---- Cable limit and the fast 360 swing ----
    private static final double LIMIT_DEG = 190;           // soft limit each way. Must stay above 180 for the swing to fit.
    private static final double UNWIND_MARGIN_DEG = 2;     // start the swing this close to a limit
    private static final double UNWIND_DONE_DEG = 6;       // swing is finished inside this error
    private static final double UNWIND_MAX_POWER = 0.9;    // how fast the swing goes
    private static final double UNWIND_KP = 0.02;          // slows the swing down as it nears the end
    private static final double UNWIND_TIMEOUT_SEC = 3.0;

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
    private static final double DEADBAND_DEG = 1.0;        // stops inside this error (raise if it hunts at the tag)
    private static final double TRACK_MAX_POWER = 0.7;     // top tracking speed (lower if it overshoots)
    private static final double FAR_ERROR_DEG = 5.0;       // extra push only beyond this error
    private static final double FAR_KP = 0.015;            // extra power per degree beyond FAR_ERROR_DEG
    private static final double MIN_POWER = 0.03;          // overcomes the servo's deadzone (lower if it overshoots)
    private static final double MANUAL_MAX_POWER = 0.4;
    private static final double DEADZONE = 0.05;

    // ---- Runaway guard: stops tracking if the error keeps growing while the turret is driven hard ----
    private static final double GUARD_SECONDS = 0.5;
    private static final double GUARD_GROWTH_DEG = 3.0;
    private static final double GUARD_MIN_POWER = 0.1;

    private double kP = 0.02;     // power per degree of error
    private double kI = 0.0;
    private double kD = 0.002;    // power per (degree/second)

    // ---- State ----
    private final ElapsedTime rowDirTimer = new ElapsedTime();
    private double rowDirX = Double.NaN, rowDirZ = Double.NaN;  // flat direction of the tag row, low ID -> high ID
    private boolean openingAim = false;                          // true when tx points at the opening, not the tags
    private final File forwardFile = AppUtil.getInstance().getSettingsFile("turret_forward.txt");
    private double forwardDeg = DEFAULT_FORWARD_DEG;
    private double servoRel;                 // unwrapped servo angle relative to forward, degrees
    private double lastRaw;
    private double turretDeg;
    private boolean autoAim = false, blue = false, feedbackLost = false, unwinding = false, wrongSign = false;
    private double unwindTarget = 0;
    private int basket = 0;
    private boolean lastA = false, lastY = false, lastBack = false, lastZero = false;
    private double integral = 0, lastError = 0, guardErr = 0;
    private boolean hasLast = false;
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

        // Initial turret angle. One analog sweep covers 270 turret degrees, so pick the turn closest to where
        // the turret was last (saved from the previous OpMode), or closest to forward if nothing was saved.
        double raw = readRawDeg();
        double rel0 = wrap180(ANALOG_SIGN * (raw - forwardDeg));
        double est = PoseStorage.turretValid ? PoseStorage.turretDeg / TURRET_PER_SERVO : 0;
        rel0 += 360.0 * Math.round((est - rel0) / 360.0);
        servoRel = rel0;
        lastRaw = raw;
        turretDeg = servoRel * TURRET_PER_SERVO;
        stallRefDeg = turretDeg;

        setPower(0);
        timer.reset();
        stallTimer.reset();
        guardTimer.reset();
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

    public void update(Gamepad gamepad, Telemetry telemetry) {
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
            unwinding = false;
            ReadWriteFile.writeFile(forwardFile, String.valueOf(forwardDeg));
        }
        lastZero = zeroCombo;

        // ---- Buttons ----
        if (gamepad.y && !lastY) {
            basket = 1 - basket;
            rowDirX = Double.NaN;   // the other CELL's row points a different way
        }
        lastY = gamepad.y;
        if (gamepad.a && !lastA) {
            autoAim = !autoAim;
            unwinding = false;
            wrongSign = false;
        }
        lastA = gamepad.a;
        if (gamepad.back && !lastBack) {
            feedbackLost = false;
            wrongSign = false;
        }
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

        // cmd is in turret-angle terms: positive = turn left (turret angle goes up)
        double cmd = 0;
        boolean tracking = false;

        if (manualActive) {
            unwinding = false;
            cmd = -manual * TURN_SIGN * MANUAL_MAX_POWER;
            integral = 0;
            hasLast = false;
        } else {
            if (autoAim && !feedbackLost && !wrongSign && !unwinding && tx != null) {
                tracking = true;
                double error = (tx - TARGET_OFFSET_DEG) * LL_SIGN;   // positive = turn right
                if (!hasLast) {
                    guardErr = error;
                    guardTimer.reset();
                }
                if (Math.abs(error) > DEADBAND_DEG) {
                    integral += error * dt;
                    double derivative = hasLast ? (error - lastError) / dt : 0;
                    double out = kP * error + kI * integral + kD * derivative;
                    // Far from the target: push harder. Near it, the gains are the same as before.
                    out += FAR_KP * Math.signum(error) * Math.max(0, Math.abs(error) - FAR_ERROR_DEG);
                    if (Math.abs(out) < MIN_POWER) out = Math.signum(error) * MIN_POWER;
                    out = Math.max(-TRACK_MAX_POWER, Math.min(TRACK_MAX_POWER, out));
                    cmd = -out;    // positive error = turn right, so the turret angle goes down
                } else {
                    integral = 0;
                }
                lastError = error;
                hasLast = true;

                // Runaway guard: driven hard, but the error keeps growing -> the sign is wrong, so stop
                if (guardTimer.seconds() > GUARD_SECONDS) {
                    if (Math.abs(cmd) > GUARD_MIN_POWER && Math.abs(error) > Math.abs(guardErr) + GUARD_GROWTH_DEG) {
                        wrongSign = true;
                    }
                    guardErr = error;
                    guardTimer.reset();
                }
                if (wrongSign) cmd = 0;

                // Pushing into a cable limit: swing a full turn the other way to keep tracking
                boolean atHigh = turretDeg >= LIMIT_DEG - UNWIND_MARGIN_DEG && cmd > 0;
                boolean atLow = turretDeg <= -LIMIT_DEG + UNWIND_MARGIN_DEG && cmd < 0;
                if (atHigh || atLow) {
                    unwinding = true;
                    unwindTarget = turretDeg - Math.signum(turretDeg) * 360.0;
                    unwindTimer.reset();
                }
            }
            if (!tracking) {
                integral = 0;
                hasLast = false;
            }

            if (unwinding) {
                double err = unwindTarget - turretDeg;
                if (Math.abs(err) < UNWIND_DONE_DEG || unwindTimer.seconds() > UNWIND_TIMEOUT_SEC) {
                    unwinding = false;
                    cmd = 0;
                } else {
                    cmd = UNWIND_KP * err;
                    if (Math.abs(cmd) < MIN_POWER) cmd = Math.signum(err) * MIN_POWER;
                    cmd = Math.max(-UNWIND_MAX_POWER, Math.min(UNWIND_MAX_POWER, cmd));
                }
            }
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

        String status = feedbackLost ? "FEEDBACK LOST (press BACK)"
                : wrongSign ? "WRONG SIGN: flip LL_SIGN (A or BACK clears)"
                  : unwinding ? "SWINGING AROUND"
                    : !autoAim ? "off"
                      : tracking ? "TRACKING" : "ON (no tag)";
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