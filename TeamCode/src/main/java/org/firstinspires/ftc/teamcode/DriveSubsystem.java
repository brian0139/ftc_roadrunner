package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class DriveSubsystem {
    private DcMotor leftFront, leftBack, rightFront, rightBack;
    private ThreeDeadWheelLocalizer localizer;

    // ---- Wheel lock tunables ----
    private static final double POS_KP = 0.06;          // power per inch of position error
    private static final double POS_KD = 0.010;         // power per (inch/second) of speed, damps the push-back
    private static final double HEAD_KP = 1.2;          // power per radian of heading error
    private static final double HEAD_KD = 0.15;         // power per (radian/second)
    private static final double POS_DEADBAND_IN = 0.4;  // no correction inside this error
    private static final double HEAD_DEADBAND_RAD = Math.toRadians(1.5);
    private static final double MIN_HOLD_POWER = 0.08;  // overcomes friction once outside the deadband
    private static final double MAX_HOLD_POWER = 0.4;   // START LOW, raise after the signs check out
    private static final double MAX_ERR_IN = 14;        // pushed farther than this (or runaway): release the lock
    private static final boolean STICK_RELEASES_LOCK = false;   // true = moving the sticks cancels the lock
    // Flip any of these if the robot pushes WITH the shove instead of against it
    private static final double FWD_SIGN = 1;
    private static final double STRAFE_SIGN = 1;
    private static final double TURN_SIGN = 1;

    private boolean locked = false;
    private boolean lastLockBtn = false;
    private Pose2d holdPose = new Pose2d(0, 0, 0);
    private String lockStatus = "off";
    private static final double WRITE_STEP = 0.01;   // ignore stick jitter smaller than this
    private final double[] sent = new double[4];     // last power written to FL, FR, BL, BR

    private void write(DcMotor m, int i, double p) {
        boolean endPoint = (p == 0 || Math.abs(p) == 1) && p != sent[i];
        if (endPoint || Math.abs(p - sent[i]) >= WRITE_STEP) {
            m.setPower(p);
            sent[i] = p;
        }
    }

    public void init(HardwareMap hw) {
        leftFront = hw.get(DcMotor.class, "leftFront");
        leftBack = hw.get(DcMotor.class, "leftBack");
        rightFront = hw.get(DcMotor.class, "rightFront");
        rightBack = hw.get(DcMotor.class, "rightBack");

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);

        // Brake when power is zero: resists being pushed even with the lock off
        for (DcMotor m : new DcMotor[]{leftFront, leftBack, rightFront, rightBack}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        localizer = new ThreeDeadWheelLocalizer(hw, MecanumDrive.PARAMS.inPerTick, new Pose2d(0, 0, 0));
    }

    private static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    private static double clamp(double v, double lim) {
        return Math.max(-lim, Math.min(lim, v));
    }

    // Per-axis correction: a minimum power outside the deadband, capped at the maximum
    private static double shape(double out, double err, double deadband) {
        if (Math.abs(err) <= deadband) return 0;
        if (Math.abs(out) < MIN_HOLD_POWER) out = Math.signum(err) * MIN_HOLD_POWER;
        return clamp(out, MAX_HOLD_POWER);
    }

    // drive: + forward, strafe: + left, twist: + turn right (same as the stick mapping)
    private void applyMix(double drive, double strafe, double twist) {
        double[] speeds = {
                (drive - strafe + twist), // front-left
                (drive + strafe - twist), // front-right
                (drive + strafe + twist), // back-left
                (drive - strafe - twist)  // back-right
        };
        double max = 0;
        for (double s : speeds) max = Math.max(max, Math.abs(s));
        if (max > 1) {
            for (int i = 0; i < speeds.length; i++) speeds[i] /= max;
        }
        write(leftFront, 0, speeds[0]);
        write(rightFront, 1, speeds[1]);
        write(leftBack, 2, speeds[2]);
        write(rightBack, 3, speeds[3]);
    }

    public double getHeadingRad() {
        return localizer.getPose().heading.toDouble();
    }

    public void update(Gamepad gamepad, Telemetry telemetry) {
        PoseVelocity2d vel = localizer.update();   // every loop: the turret needs the heading

        // Left bumper (gamepad1) toggles the wheel lock
        if (gamepad.left_bumper && !lastLockBtn) {
            locked = !locked;
            if (locked) {
                // hold wherever we are right now
                holdPose = localizer.getPose();
                lockStatus = "ON";
            } else {
                lockStatus = "off";
            }
        }
        lastLockBtn = gamepad.left_bumper;

        double stickDrive = -gamepad.left_stick_y * 0.7;
        double stickStrafe = -gamepad.left_stick_x * 0.5;
        double stickTwist = gamepad.right_stick_x * 0.5;
        boolean sticksMoved = Math.abs(stickDrive) + Math.abs(stickStrafe) + Math.abs(stickTwist) > 0.3;

        if (locked && STICK_RELEASES_LOCK && sticksMoved) {
            locked = false;
            lockStatus = "off (stick moved)";
        }

        if (locked) {
            Pose2d pose = localizer.getPose();
            double h = pose.heading.toDouble();

            double ex = holdPose.position.x - pose.position.x;
            double ey = holdPose.position.y - pose.position.y;
            double eh = wrap(holdPose.heading.toDouble() - h);
            double dist = Math.hypot(ex, ey);

            // Error in the robot's own frame: forward, and to the left
            double fwdErr = Math.cos(h) * ex + Math.sin(h) * ey;
            double leftErr = -Math.sin(h) * ex + Math.cos(h) * ey;

            if (dist > MAX_ERR_IN) {
                locked = false;
                lockStatus = "RELEASED (error over " + (int) MAX_ERR_IN + " in)";
                applyMix(0, 0, 0);
            } else {
                double fwd = shape(POS_KP * fwdErr - POS_KD * vel.linearVel.x, fwdErr, POS_DEADBAND_IN) * FWD_SIGN;
                double left = shape(POS_KP * leftErr - POS_KD * vel.linearVel.y, leftErr, POS_DEADBAND_IN) * STRAFE_SIGN;
                double turnLeft = shape(HEAD_KP * eh - HEAD_KD * vel.angVel, eh, HEAD_DEADBAND_RAD) * TURN_SIGN; // + = counterclockwise

                applyMix(fwd, left, -turnLeft);   // twist + means turn right, so negate
                telemetry.addData("Lock error", "fwd %.1f in  left %.1f in  head %.1f deg",
                        fwdErr, leftErr, Math.toDegrees(eh));
            }
        } else {
            applyMix(stickDrive, stickStrafe, stickTwist);
        }

        telemetry.addData("WHEEL LOCK", lockStatus);
    }

    public void stop() {
        leftFront.setPower(0);
        rightFront.setPower(0);
        leftBack.setPower(0);
        rightBack.setPower(0);
    }
}