package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class FlowerIntakeSubsystem {
    private Servo flowerL, flowerR;
    private final ElapsedTime timer = new ElapsedTime();

    // ---- Tunables ----
    private static final double BOTTOM_POS = 0.46;        // flower fully down
    private static final double DEFAULT_TOP_POS = 0.0;    // flower fully up
    private static final double HALF_FRACTION = 0.5;     // halfway position = this fraction of the way from bottom to top
    private static final double TOP_STEP = 0.01;          // change per stick-click press
    private static final double SPEED = 0.8;              // position units/sec when moving between positions

    // The two servos sit on opposite sides, so one usually needs the opposite direction.
    // If they fight each other (buzzing, heat), flip DIR_R. If both are mounted the same way, set both the same.
    private static final Servo.Direction DIR_L = Servo.Direction.REVERSE;
    private static final Servo.Direction DIR_R = Servo.Direction.FORWARD;

    // Trim for the right servo if the two don't line up (added to its commanded position, can be negative)
    private static final double RIGHT_OFFSET = 0.0;

    private static final int DOWN = 0, HALF = 1, UP = 2;

    private double target = BOTTOM_POS;   // where the servos are being commanded now
    private int mode = DOWN;
    private double topPos;
    private boolean lastY = false, lastA = false, lastB = false;
    private boolean lastPlus = false, lastMinus = false;
    private double lastSent = -1;         // only write to the hub when the target changes
    private boolean lastSpinning = false;

    public void init(HardwareMap hw) {
        flowerL = hw.get(Servo.class, "flowerL");
        flowerR = hw.get(Servo.class, "flowerR");
        flowerL.setDirection(DIR_L);
        flowerR.setDirection(DIR_R);

        // Resets every init: flower starts fully up, top limit back to the default
        topPos = DEFAULT_TOP_POS;
        target = topPos;
        mode = UP;
        lastSpinning = false;
        send(target);
        timer.reset();
    }

    private void send(double p) {
        flowerL.setPosition(p);
        flowerR.setPosition(Math.max(0, Math.min(1, p + RIGHT_OFFSET)));
        lastSent = p;
    }

    /**
     * Flywheel on = flower down, flywheel off = flower up. Acts only when the flywheel changes,
     * so the driver's buttons still work in between.
     */
    public void followFlywheel(boolean spinning) {
        if (spinning != lastSpinning) mode = spinning ? DOWN : UP;
        lastSpinning = spinning;
    }

    public void update(Gamepad gamepad, Telemetry telemetry) {
        double dt = Math.min(timer.seconds(), 0.1);
        timer.reset();

        // Adjust the top limit: right stick click = raise it, left stick click = lower it
        // Adjust the top limit: right stick click = raise it (lower number), left stick click = lower it
        if (gamepad.right_stick_button && !lastPlus) topPos -= TOP_STEP;
        if (gamepad.left_stick_button && !lastMinus) topPos += TOP_STEP;
        lastPlus = gamepad.right_stick_button;
        lastMinus = gamepad.left_stick_button;
        topPos = Math.max(0.0, Math.min(BOTTOM_POS - 0.02, topPos));

        // Triangle (Y) = up, cross (A) = down, circle (B) = toggle halfway / down
        if (gamepad.y && !lastY) mode = UP;
        if (gamepad.a && !lastA) mode = DOWN;
        if (gamepad.b && !lastB) mode = (mode == HALF) ? DOWN : HALF;
        lastY = gamepad.y;
        lastA = gamepad.a;
        lastB = gamepad.b;

        double halfPos = BOTTOM_POS + HALF_FRACTION * (topPos - BOTTOM_POS);
        double goal = (mode == UP) ? topPos : (mode == HALF ? halfPos : BOTTOM_POS);

        // Glide toward the goal at SPEED
        double step = SPEED * dt;
        if (target < goal) target = Math.min(goal, target + step);
        else if (target > goal) target = Math.max(goal, target - step);
        if (Math.abs(target - lastSent) > 0.0005) send(target);

        telemetry.addData("Flower", mode == UP ? "UP" : (mode == HALF ? "HALF" : "DOWN"));
        telemetry.addData("Flower target", "%.3f", target);
        telemetry.addData("Flower top limit", "%.3f", topPos);
    }

    public void stop() {
        // Servos hold their last position
    }
}