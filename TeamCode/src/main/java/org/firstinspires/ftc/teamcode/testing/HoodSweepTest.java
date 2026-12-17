package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "HoodSweepTest", group = "Test")
public class HoodSweepTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Servo hood = hardwareMap.get(Servo.class, "hood");
        double lo = 0.1, hi = 0.6;       // keep inside the hood's free travel
        double speed = 0.1;              // position units per second
        double pos = lo;
        double dir = 1;
        boolean lastUp = false, lastDown = false;
        ElapsedTime loop = new ElapsedTime();
        double worst = 0;

        waitForStart();
        loop.reset();
        while (opModeIsActive()) {
            double dt = loop.seconds();
            loop.reset();
            worst = Math.max(worst, dt);

            if (gamepad1.dpad_up && !lastUp) speed += 0.05;
            if (gamepad1.dpad_down && !lastDown) speed = Math.max(0.05, speed - 0.05);
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            pos += dir * speed * dt;
            if (pos >= hi) { pos = hi; dir = -1; }
            if (pos <= lo) { pos = lo; dir = 1; }
            hood.setPosition(pos);

            telemetry.addData("speed (dpad up/down)", "%.2f", speed);
            telemetry.addData("loop ms", "%.1f", dt * 1000);
            telemetry.addData("worst loop ms", "%.1f", worst * 1000);
            telemetry.update();
        }
    }
}