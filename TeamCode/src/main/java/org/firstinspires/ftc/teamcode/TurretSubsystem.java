package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class TurretSubsystem {
    private CRServo turretL, turretR;
    private Limelight3A limelight;
    private final ElapsedTime timer = new ElapsedTime();

    // ---- Manual control tunables ----
    private static final double MANUAL_MAX_POWER = 0.4;  // power at a full trigger (start low, raise later)
    private static final double DEADZONE = 0.05;
    private static final double TURN_SIGN = 1;           // flip to -1 if the right trigger turns it left
    // Both were FORWARD in servo mode, so the same power should push the gear the same way.
    // If the two servos fight each other, flip ONE of these to REVERSE.
    private static final DcMotorSimple.Direction DIR_L = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction DIR_R = DcMotorSimple.Direction.FORWARD;

    // ---- Auto-aim tunables (Limelight) ----
    // Index 0 = audience side, index 1 = side opposite the audience
    private static final int[][] RED_CLUSTERS = {{34, 37}, {30, 33}};
    private static final int[][] BLUE_CLUSTERS = {{38, 41}, {42, 45}};
    private static final int PIPELINE = 0;
    private static final double TRACK_SIGN = 1;          // flip to -1 if it turns away from the tag
    private static final double TARGET_OFFSET_DEG = 0;   // aim offset if the camera isn't lined up with the shooter
    private static final double DEADBAND_DEG = 0.5;
    private static final double TRACK_MAX_POWER = 0.4;   // cap on tracking power
    private static final double MIN_POWER = 0.05;        // overcomes the servo's deadzone

    private double kP = 0.02;     // power per degree of error
    private double kI = 0.0;
    private double kD = 0.002;    // power per (degree/second)

    // ---- State ----
    private boolean blueAlliance = false;
    private int basket = 0;       // 0 = audience side, 1 = opposite side
    private boolean lastY = false;
    private boolean autoAim = false;
    private boolean lastA = false;
    private double integral = 0, lastError = 0;
    private boolean hasLast = false;
    private double lastPower = 9;  // only write to the hub when the power changes

    public void init(HardwareMap hw) {
        turretL = hw.get(CRServo.class, "turretL");
        turretR = hw.get(CRServo.class, "turretR");
        turretL.setDirection(DIR_L);
        turretR.setDirection(DIR_R);
        setPower(0);

        limelight = hw.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(PIPELINE);
        limelight.setPollRateHz(100);
        limelight.start();

        timer.reset();
    }

    public void setAlliance(boolean blue) {
        blueAlliance = blue;
        basket = 0;
    }

    private void setPower(double p) {
        if (Math.abs(p - lastPower) > 0.005) {
            turretL.setPower(p);
            turretR.setPower(p);
            lastPower = p;
        }
    }

    public void update(Gamepad gamepad, Telemetry telemetry) {
        double dt = Math.min(timer.seconds(), 0.1);
        timer.reset();

        // Y swaps between the two baskets on your alliance
        if (gamepad.y && !lastY) basket = 1 - basket;
        lastY = gamepad.y;

        int[] range = (blueAlliance ? BLUE_CLUSTERS : RED_CLUSTERS)[basket];
        int minId = range[0], maxId = range[1];

        // Average tx over the visible tags in the cluster
        Double tx = null;
        int tagCount = 0;
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            double sum = 0;
            for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
                int id = f.getFiducialId();
                if (id >= minId && id <= maxId) {
                    sum += f.getTargetXDegrees();
                    tagCount++;
                }
            }
            if (tagCount > 0) tx = sum / tagCount;
        }

        // Triggers: manual control (right = right, left = left)
        double manual = gamepad.right_trigger - gamepad.left_trigger;
        boolean manualActive = Math.abs(manual) >= DEADZONE;

        // A toggles auto-aim on/off
        if (gamepad.a && !lastA) autoAim = !autoAim;
        lastA = gamepad.a;

        boolean tracking = autoAim && tx != null && !manualActive;

        double power = 0;
        if (manualActive) {
            power = manual * MANUAL_MAX_POWER * TURN_SIGN;
        } else if (tracking) {
            double error = tx - TARGET_OFFSET_DEG;
            if (Math.abs(error) > DEADBAND_DEG) {
                integral += error * dt;
                double derivative = hasLast && dt > 0 ? (error - lastError) / dt : 0;
                power = kP * error + kI * integral + kD * derivative;
                if (Math.abs(power) < MIN_POWER) power = Math.signum(error) * MIN_POWER;
                power = Math.max(-TRACK_MAX_POWER, Math.min(TRACK_MAX_POWER, power)) * TRACK_SIGN;
            } else {
                integral = 0;
            }
            lastError = error;
            hasLast = true;
        }

        if (!tracking) {
            integral = 0;
            hasLast = false;
        }

        setPower(power);

        telemetry.addData("Turret power", "%.2f", power);
        telemetry.addData("Tags seen", tagCount);
        telemetry.addData("tx (deg)", tx == null ? "none" : String.format("%.2f", tx));
        telemetry.addData("Auto-aim", autoAim ? (tracking ? "TRACKING" : "ON (no tag)") : "off");
        telemetry.addData("Target", (blueAlliance ? "BLUE " : "RED ") + minId + "-" + maxId);
    }

    public void stop() {
        setPower(0);
        limelight.stop();
    }
}