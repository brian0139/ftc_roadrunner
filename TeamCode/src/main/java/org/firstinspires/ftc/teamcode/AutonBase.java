package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public abstract class AutonBase extends LinearOpMode {
    // ---- Subclasses fill these in ----
    protected abstract Pose2d startPose();
    protected abstract TrajectoryActionBuilder buildPath(TrajectoryActionBuilder b);

    protected DcMotor intake, shooter;
    protected Servo stopper, flower, hood, turretL, turretR;
    protected Limelight3A limelight;

    // ---- Shooter / intake / stopper (match teleop) ----
    private static final double SHOOTER_POWER = 0.8;
    private static final double INTAKE_POWER = 0.65;
    private static final double CLOSED_POS = 0.5;
    private static final double OPEN_POS = 0.67;
    private static final double INTAKE_LEAD_SECONDS = 0.2;  // intake runs this long before the stopper opens

    // ---- Hood ----
    private static final double HOOD_START = 0.0;       // hood position at init
    private static final double HOOD_SHOOT_POS = 0.1;   // hood position during the auton (tune this)

    // ---- Flower (match FlowerIntakeSubsystem) ----
    private static final double FLOWER_BOTTOM = 0.040;  // flower starts here at init
    private static final double FLOWER_TOP = 0.46;
    private static final double FLOWER_HALF_FRACTION = 0.28;
    private static final double FLOWER_HALF =
            FLOWER_BOTTOM + FLOWER_HALF_FRACTION * (FLOWER_TOP - FLOWER_BOTTOM);

    // ---- Turret (match TurretSubsystem) ----
    private static final double TURRET_START = 0.5;
    private static final double TURRET_MIN = 0.1;
    private static final double TURRET_MAX = 0.9;
    private static final Servo.Direction TURRET_DIR_L = Servo.Direction.FORWARD;
    private static final Servo.Direction TURRET_DIR_R = Servo.Direction.FORWARD;
    private static final double DEG_PER_POS = 262.5;
    private static final double TRACK_SIGN = 1;
    private static final double TARGET_OFFSET_DEG = 0;
    private static final double DEADBAND_DEG = 0.5;
    private static final double MAX_RATE_DPS = 90;
    private static final double KP = 6.0;
    private static final double KD = 0.1;

    // ---- Aim-before-shoot behavior ----
    private static final double LOCK_DEG = 1.0;        // counts as locked inside this error
    private static final double LOCK_HOLD_SEC = 0.15;  // must stay locked this long
    private static final double AIM_TIMEOUT_SEC = 1.5; // give up and shoot anyway after this

    private double turretTarget = TURRET_START;

    private void initHardware() {
        intake = hardwareMap.get(DcMotor.class, "intake");
        shooter = hardwareMap.get(DcMotor.class, "shooter");
        stopper = hardwareMap.get(Servo.class, "stopper");
        flower = hardwareMap.get(Servo.class, "flowerL");
        hood = hardwareMap.get(Servo.class, "hood");
        turretL = hardwareMap.get(Servo.class, "turretL");
        turretR = hardwareMap.get(Servo.class, "turretR");

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);

        // Start state: stopper closed, hood and flower at their start positions
        stopper.setPosition(CLOSED_POS);
        hood.setPosition(HOOD_START);
        flower.setDirection(Servo.Direction.REVERSE);
        flower.setPosition(FLOWER_TOP);   // was FLOWER_BOTTOM: start fully up

        turretL.setDirection(TURRET_DIR_L);
        turretR.setDirection(TURRET_DIR_R);
        turretL.setPosition(turretTarget);
        turretR.setPosition(turretTarget);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.setPollRateHz(100);
        limelight.start();
    }

    @Override
    public void runOpMode() {
        initHardware();

        Pose2d start = startPose();
        MecanumDrive drive = new MecanumDrive(hardwareMap, start);
        TrajectoryActionBuilder path = buildPath(drive.actionBuilder(start));

        waitForStart();
        if (isStopRequested()) return;

        flower.setPosition(FLOWER_TOP);   // raise the flower for the whole auton
        hood.setPosition(HOOD_SHOOT_POS);

        Actions.runBlocking(new SequentialAction(
                path.build(),
                new InstantAction(() -> {
                    shooter.setPower(0);
                    intake.setPower(0);
                    stopper.setPosition(CLOSED_POS);
                })
        ));

        limelight.stop();
    }

    // ================= Actions for the paths to use =================

    // Spin up the flywheel while the turret locks on the basket tags, then shoot
    protected Action aimThenShoot(int minId, int maxId, double spinUpSeconds, double feedSeconds) {
        return new SequentialAction(
                new InstantAction(() -> shooter.setPower(SHOOTER_POWER)),  // 1. flywheel starts first
                new AimAction(minId, maxId),
                shoot(spinUpSeconds, feedSeconds)
        );
    }

    // 1. flywheel  2. intake  3. open the stopper (the balls shoot)  4. close it again
    protected Action shoot(double spinUpSeconds, double feedSeconds) {
        return new SequentialAction(
                new InstantAction(() -> shooter.setPower(SHOOTER_POWER)),
                new SleepAction(spinUpSeconds),
                new InstantAction(() -> intake.setPower(INTAKE_POWER)),
                new SleepAction(INTAKE_LEAD_SECONDS),
                new InstantAction(() -> stopper.setPosition(OPEN_POS)),
                new SleepAction(feedSeconds),
                new InstantAction(() -> {
                    intake.setPower(0);
                    stopper.setPosition(CLOSED_POS);
                })
        );
    }

    protected Action intakeBalls(double seconds) {
        return new SequentialAction(
                new InstantAction(() -> intake.setPower(INTAKE_POWER)),
                new SleepAction(seconds),
                new InstantAction(() -> intake.setPower(0))
        );
    }

    // ================= Turret aiming =================

    private Double readTx(int minId, int maxId) {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return null;
        double sum = 0;
        int count = 0;
        for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
            int id = f.getFiducialId();
            if (id >= minId && id <= maxId) {
                sum += f.getTargetXDegrees();
                count++;
            }
        }
        return count > 0 ? sum / count : null;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    // Runs the turret PID until locked on the tags or the timeout passes
    private class AimAction implements Action {
        private final int minId, maxId;
        private boolean started = false;
        private final ElapsedTime total = new ElapsedTime();
        private final ElapsedTime lockTimer = new ElapsedTime();
        private final ElapsedTime dtTimer = new ElapsedTime();
        private double lastError = 0;
        private boolean hasLast = false;

        AimAction(int minId, int maxId) {
            this.minId = minId;
            this.maxId = maxId;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            if (!started) {
                started = true;
                total.reset();
                lockTimer.reset();
                dtTimer.reset();
                hasLast = false;
            }
            double dt = Math.min(dtTimer.seconds(), 0.1);
            dtTimer.reset();

            Double tx = readTx(minId, maxId);
            if (tx != null) {
                double error = tx - TARGET_OFFSET_DEG;
                double rate = 0;
                if (Math.abs(error) > DEADBAND_DEG) {
                    double d = (hasLast && dt > 0) ? (error - lastError) / dt : 0;
                    rate = clamp(KP * error + KD * d, -MAX_RATE_DPS, MAX_RATE_DPS);
                }
                turretTarget = clamp(turretTarget + (rate / DEG_PER_POS) * dt * TRACK_SIGN,
                        TURRET_MIN, TURRET_MAX);
                turretL.setPosition(turretTarget);
                turretR.setPosition(turretTarget);
                lastError = error;
                hasLast = true;
                if (Math.abs(error) > LOCK_DEG) lockTimer.reset();
            } else {
                lockTimer.reset();   // no tag visible: not locked
                hasLast = false;
            }

            boolean locked = lockTimer.seconds() >= LOCK_HOLD_SEC;
            boolean timedOut = total.seconds() >= AIM_TIMEOUT_SEC;
            return !(locked || timedOut);   // true = keep running
        }
    }
}