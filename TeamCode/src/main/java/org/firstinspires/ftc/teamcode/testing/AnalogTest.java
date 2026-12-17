package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;


@TeleOp(name = "AnalogTest", group = "Test")
public class AnalogTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        AnalogInput fb = hardwareMap.get(AnalogInput.class, "turretPos");
        CRServo s = hardwareMap.get(CRServo.class, "turretL");
        double min = 99, max = -99;

        waitForStart();
        while (opModeIsActive()) {
            s.setPower(0);
            double v = fb.getVoltage();
            min = Math.min(min, v);
            max = Math.max(max, v);
            if (gamepad1.a) { min = 99; max = -99; }   // A = reset min/max

            telemetry.addData("Voltage", "%.3f V", v);
            telemetry.addData("Angle (V / 3.3 x 360)", "%.1f deg", v / 3.3 * 360);
            telemetry.addData("Min / Max", "%.3f / %.3f", min, max);
            telemetry.addLine("Press A to reset min/max");
            telemetry.update();
        }
    }
}