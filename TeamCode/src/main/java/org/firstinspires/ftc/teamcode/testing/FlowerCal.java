package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "FlowerCal", group = "Test")
public class FlowerCal extends LinearOpMode {
    @Override
    public void runOpMode() {
        Servo l = hardwareMap.get(Servo.class, "flowerL");
        Servo r = hardwareMap.get(Servo.class, "flowerR");
        l.setDirection(Servo.Direction.REVERSE);   // same as AutonBase
        r.setDirection(Servo.Direction.FORWARD);
        double pos = 0.46;
        boolean up = false, down = false;
        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.dpad_up && !up) pos += 0.01;
            if (gamepad1.dpad_down && !down) pos -= 0.01;
            up = gamepad1.dpad_up;
            down = gamepad1.dpad_down;
            pos = Math.max(0, Math.min(1, pos));
            l.setPosition(pos);
            r.setPosition(pos);
            telemetry.addData("pos (dpad up/down)", "%.2f", pos);
            telemetry.update();
        }
    }
}