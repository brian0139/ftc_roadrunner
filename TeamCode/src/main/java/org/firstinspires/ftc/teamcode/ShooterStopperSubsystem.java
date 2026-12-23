package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class ShooterStopperSubsystem {
    private Servo stopper;
    private boolean open = false;
    private boolean lastB = false;
    private boolean lastFlywheelOn = false;
    private boolean waitingForSpeed = false;        // open by itself once the flywheel is ready
    private final ElapsedTime openTimer = new ElapsedTime();

    // Tunables: find these by testing
    private static final double CLOSED_POS = 0.5;  // blocks balls before the flywheel
    private static final double OPEN_POS = 0.67;    // lets balls through

    public void init(HardwareMap hw) {
        stopper = hw.get(Servo.class, "stopper");
        stopper.setPosition(CLOSED_POS);
    }

    public void update(Gamepad gamepad, boolean flywheelOn, boolean flywheelReady, Telemetry telemetry) {
        boolean wasOpen = open;

        // Flywheel turned on: wait for speed. Turned off: close the gate.
        if (flywheelOn != lastFlywheelOn) {
            waitingForSpeed = flywheelOn;
            open = false;
        }
        lastFlywheelOn = flywheelOn;

        // Open once per flywheel start. It stays open while the speed dips between balls.
        if (waitingForSpeed && flywheelReady) {
            open = true;
            waitingForSpeed = false;
        }

        // B (circle) still toggles by hand, and cancels the automatic opening
        if (gamepad.b && !lastB) {
            open = !open;
            waitingForSpeed = false;
        }
        lastB = gamepad.b;

        if (open && !wasOpen) openTimer.reset();

        stopper.setPosition(open ? OPEN_POS : CLOSED_POS);
        telemetry.addData("Stopper", open ? "OPEN" : "CLOSED");
    }

    /** Manual B toggle only, with no automatic opening (used by the test OpModes). */
    public void update(Gamepad gamepad, Telemetry telemetry) {
        update(gamepad, false, false, telemetry);
    }

    public boolean isOpen() {
        return open;
    }

    /** True once the gate has been open for at least this long. */
    public boolean isOpenFor(double seconds) {
        return open && openTimer.seconds() >= seconds;
    }

    public void stop() {
        // Servo holds its last position
    }
}