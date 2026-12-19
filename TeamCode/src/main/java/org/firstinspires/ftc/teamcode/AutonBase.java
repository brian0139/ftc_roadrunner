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
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.io.File;
import com.acmerobotics.roadrunner.ParallelAction;

public abstract class AutonBase extends LinearOpMode {
    // ---- Subclasses fill these in ----
    protected abstract Pose2d startPose();
    protected abstract TrajectoryActionBuilder buildPath(TrajectoryActionBuilder b);

    protected DcMotor intake;
    protected DcMotorEx shooter;
    protected Servo stopper, flowerL, flowerR, hood;
    protected CRServo turretL, turretR;
    protected AnalogInput turretFeedback;
    protected Limelight3A limelight;

    // ---- Shooter / intake / stopper (match teleop) ----
    private static final double SHOOTER_POWER = 0.98;
    private static final double INTAKE_POWER = 0.85;
    private static final double CLOSED_POS = 0.5;
    private static final double OPEN_POS = 0.67;
    //    private static final double INTAKE_LEAD_SECONDS = 0.2;  // intake runs this long before the stopper opens
    private static final double MIN_SPINUP_SECONDS = 1.0;   // gate won't open until the flywheel has run this long
    private static final double OUTTAKE_POWER = 0.5;        // match teleop
    private static final double OUTTAKE_SECONDS = 0.1;      // short reverse to back the balls off the gate
    // ---- Hood ----
    private static final double HOOD_START = 0.0;       // hood position at init
    private static final double HOOD_SHOOT_POS = 0.57;   // hood position during the auton (tune this)

    // ---- Flower (match FlowerIntakeSubsystem) ----
    private static final double FLOWER_TOP = 0.0;              // = DEFAULT_TOP_POS (fully up)
    private static final double FLOWER_BOTTOM = 0.46;          // = BOTTOM_POS (fully down)
    private static final double FLOWER_MID_FRACTION = 0.5;     // = HALF_FRACTION
    private static final double FLOWER_MID =
            FLOWER_BOTTOM + FLOWER_MID_FRACTION * (FLOWER_TOP - FLOWER_BOTTOM);   // = 0.23
    private static final Servo.Direction FLOWER_DIR_L = Servo.Direction.REVERSE;  // = DIR_L
    private static final Servo.Direction FLOWER_DIR_R = Servo.Direction.FORWARD;  // = DIR_R
    private static final double FLOWER_RIGHT_OFFSET = 0.0;     // = RIGHT_OFFSET
    private static final boolean RAISE_FLOWER_AFTER_SHOT = false;   // true = go back to the top after each shot
    // ---- Turret (MATCH your TurretSubsystem values) ----
    private static final double ANALOG_SIGN = 1;
    private static final double TURRET_PER_SERVO = 30.0 / 40.0;
    private static final double POWER_SIGN = 1;
    private static final double LL_SIGN = 1;
    private static final DcMotorSimple.Direction TURRET_DIR_L = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction TURRET_DIR_R = DcMotorSimple.Direction.FORWARD;
    private static final double LIMIT_DEG = 190;            // cable limit each way
    private static final double TARGET_OFFSET_DEG = 0;
    private static final double DEADBAND_DEG = 0.5;
    private static final double TRACK_MAX_POWER = 0.35;
    private static final double MIN_POWER = 0.06;
    private static final double KP = 0.02;
    private static final double KD = 0.002;

    // ---- Aim-before-shoot behavior ----
    private static final double LOCK_DEG = 1.0;        // counts as locked inside this error
    private static final double LOCK_HOLD_SEC = 0.15;  // must stay locked this long
    private static final double AIM_TIMEOUT_SEC = 1.5; // give up and shoot anyway after this

    // ---- Turret angle state ----
    private final File forwardFile = AppUtil.getInstance().getSettingsFile("turret_forward.txt");
    private double servoRel, lastRaw, turretDeg;
    private double lastTurretPower = 9;

    private static double wrap180(double a) {
        while (a > 180) a -= 360;
        while (a <= -180) a += 360;
        return a;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private double readRawDeg() {
        return turretFeedback.getVoltage() / turretFeedback.getMaxVoltage() * 360.0;
    }

    private void updateTurretAngle() {
        double raw = readRawDeg();
        servoRel += ANALOG_SIGN * wrap180(raw - lastRaw);
        lastRaw = raw;
        turretDeg = servoRel * TURRET_PER_SERVO;
    }

    private void setTurretPower(double p) {
        if (Math.abs(p - lastTurretPower) > 0.005) {
            turretL.setPower(p);
            turretR.setPower(p);
            lastTurretPower = p;
        }
    }

    private void setFlower(double p) {
        flowerL.setPosition(p);
        flowerR.setPosition(clamp(p + FLOWER_RIGHT_OFFSET, 0, 1));
    }

    private void initHardware() {
        intake = hardwareMap.get(DcMotor.class, "intake");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        stopper = hardwareMap.get(Servo.class, "stopper");
        flowerL = hardwareMap.get(Servo.class, "flowerL");
        flowerR = hardwareMap.get(Servo.class, "flowerR");
        hood = hardwareMap.get(Servo.class, "hood");
        turretL = hardwareMap.get(CRServo.class, "turretL");
        turretR = hardwareMap.get(CRServo.class, "turretR");
        turretFeedback = hardwareMap.get(AnalogInput.class, "turretPos");

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setVelocityPIDFCoefficients(ShooterSubsystem.kP, ShooterSubsystem.kI,
                ShooterSubsystem.kD, ShooterSubsystem.kF);


        // Start state: stopper closed, hood at its start, flower fully up
        stopper.setPosition(CLOSED_POS);
        hood.setPosition(HOOD_START);
        flowerL.setDirection(FLOWER_DIR_L);
        flowerR.setDirection(FLOWER_DIR_R);
        setFlower(FLOWER_TOP);

        turretL.setDirection(TURRET_DIR_L);
        turretR.setDirection(TURRET_DIR_R);

        // Work out the turret angle from the analog reading, using the saved "straight forward" value
        double forwardDeg = 0;
        try {
            if (forwardFile.exists()) {
                forwardDeg = Double.parseDouble(ReadWriteFile.readFile(forwardFile).trim());
            }
        } catch (Exception e) {
            forwardDeg = 0;
        }
        double raw = readRawDeg();
        double rel0 = wrap180(ANALOG_SIGN * (raw - forwardDeg));
        double est = PoseStorage.turretValid ? PoseStorage.turretDeg / TURRET_PER_SERVO : 0;
        rel0 += 360.0 * Math.round((est - rel0) / 360.0);
        servoRel = rel0;
        lastRaw = raw;
        turretDeg = servoRel * TURRET_PER_SERVO;
        setTurretPower(0);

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

        setFlower(FLOWER_TOP);   // keep the flower raised for the whole auton
        hood.setPosition(HOOD_SHOOT_POS);

        Actions.runBlocking(new SequentialAction(
                path.build(),
                new InstantAction(() -> {
                    shooter.setPower(0);
                    intake.setPower(0);
                    stopper.setPosition(CLOSED_POS);
                    setTurretPower(0);
                })
        ));

        // Hand the turret angle to teleop so it starts in the right turn
        PoseStorage.turretDeg = turretDeg;
        PoseStorage.turretValid = true;
        limelight.stop();
    }

    // ================= Actions for the paths to use =================

    // Spin up the flywheel while the turret locks on the basket tags, then shoot
// 1. hood up slightly  2. flywheel + intake start together  3. aim while waiting ~1 s  4. open the gate  5. close it again
// 1. hood up  2. flywheel starts + intake backs balls off the gate  3. aim and wait out the spin-up
// 4. gate opens and intake runs forward together  5. close the gate
    // 1. hood up + flower lowers to the middle  2. flywheel starts + intake backs balls off the gate
// 3. aim and wait out the spin-up  4. gate opens and intake runs forward  5. close the gate
    protected Action aimThenShoot(int minId, int maxId, double hoodpos, double shotPower, double feedSeconds) {
        return new SequentialAction(
                new InstantAction(() -> {
                    hood.setPosition(hoodpos);
                    setFlower(FLOWER_MID);
                }),
                new InstantAction(() -> {
                    shooter.setPower(shotPower);
                    intake.setPower(-OUTTAKE_POWER);
                }),
                new ParallelAction(
                        new AimAction(minId, maxId),
                        new SleepAction(MIN_SPINUP_SECONDS),
                        new SequentialAction(
                                new SleepAction(OUTTAKE_SECONDS),
                                new InstantAction(() -> intake.setPower(0))
                        )
                ),
                new InstantAction(() -> {
                    stopper.setPosition(OPEN_POS);
                    intake.setPower(INTAKE_POWER);
                }),
                new SleepAction(feedSeconds),
                new InstantAction(() -> {
                    shooter.setPower(0.3);
                    intake.setPower(0);
                    stopper.setPosition(CLOSED_POS);
                    if (RAISE_FLOWER_AFTER_SHOT) setFlower(FLOWER_TOP);
                })
        );
    }

    protected Action dumbShoot(double hoodpos, double shotPower, double feedSeconds){
        return new SequentialAction(
                new InstantAction(() -> {
                    hood.setPosition(hoodpos);
                    setFlower(FLOWER_MID);
                }),
                new InstantAction(() -> {
                    shooter.setPower(shotPower);
                    intake.setPower(-OUTTAKE_POWER);
                }),
                new ParallelAction(
                        new SleepAction(MIN_SPINUP_SECONDS),
                        new SequentialAction(
                                new SleepAction(OUTTAKE_SECONDS),
                                new InstantAction(() -> intake.setPower(0))
                        )
                ),
                new InstantAction(() -> {
                    stopper.setPosition(OPEN_POS);
                    intake.setPower(0.81);
                }),
                new SleepAction(feedSeconds),
                new InstantAction(() -> {
                    shooter.setPower(0.3);
                    intake.setPower(0);
                    stopper.setPosition(CLOSED_POS);
                    if (RAISE_FLOWER_AFTER_SHOT) setFlower(FLOWER_TOP);
                })
        );
    }
    protected Action lowerFlower() {
        return new InstantAction(() -> setFlower(FLOWER_BOTTOM));
    }
    protected Action raiseFlower() {
        return new InstantAction(() -> setFlower(FLOWER_TOP));
    }
    protected Action intakeOn() {
        return new InstantAction(() -> intake.setPower(INTAKE_POWER));
    }

    protected Action intakeOff() {
        return new InstantAction(() -> intake.setPower(0));
    }

    protected Action intakeBalls(double seconds) {
        return new SequentialAction(
                new InstantAction(() -> intake.setPower(INTAKE_POWER)),
                new SleepAction(seconds),
                new InstantAction(() -> intake.setPower(0))
        );
    }

    protected Action intakeON() {
        return new SequentialAction(
                new InstantAction(() -> intake.setPower(INTAKE_POWER))
        );
    }

    protected Action intakeOFF() {
        return new SequentialAction(
                new InstantAction(() -> intake.setPower(0))
        );
    }

    protected Action flowerDOWN() {
        return new ParallelAction(
                new InstantAction(() -> flowerR.setPosition(.75)),
                new InstantAction(() -> flowerL.setPosition(.75))
        );
    }

    protected Action flowerUP() {
        return new ParallelAction(
                new InstantAction(() -> flowerR.setPosition(0)),
                new InstantAction(() -> flowerL.setPosition(0))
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

    // Turns the continuous turret from the Limelight reading until locked, or until the timeout passes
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
                lastRaw = readRawDeg();   // resync the angle tracking before turning
            }
            double dt = Math.max(Math.min(dtTimer.seconds(), 0.1), 1e-3);
            dtTimer.reset();
            updateTurretAngle();

            double cmd = 0;   // positive = turret angle goes up (turn left)
            Double tx = readTx(minId, maxId);
            if (tx != null) {
                double error = (tx - TARGET_OFFSET_DEG) * LL_SIGN;   // positive = the tag is to the right
                if (Math.abs(error) > DEADBAND_DEG) {
                    double d = hasLast ? (error - lastError) / dt : 0;
                    double out = KP * error + KD * d;
                    if (Math.abs(out) < MIN_POWER) out = Math.signum(error) * MIN_POWER;
                    out = clamp(out, -TRACK_MAX_POWER, TRACK_MAX_POWER);
                    cmd = -out;
                }
                lastError = error;
                hasLast = true;
                if (Math.abs(error) > LOCK_DEG) lockTimer.reset();
            } else {
                lockTimer.reset();   // no tag visible: not locked
                hasLast = false;
            }

            // Cable limits: never drive further out
            if (turretDeg >= LIMIT_DEG && cmd > 0) cmd = 0;
            if (turretDeg <= -LIMIT_DEG && cmd < 0) cmd = 0;

            setTurretPower(cmd * POWER_SIGN);

            boolean done = lockTimer.seconds() >= LOCK_HOLD_SEC || total.seconds() >= AIM_TIMEOUT_SEC;
            if (done) setTurretPower(0);
            return !done;   // true = keep running
        }
    }
}
