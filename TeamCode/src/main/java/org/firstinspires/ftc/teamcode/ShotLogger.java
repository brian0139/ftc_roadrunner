package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

public class ShotLogger {
    private final File file = new File(AppUtil.FIRST_FOLDER, "shotlog.csv");
    private int logged = 0;
    private boolean lastBtn = false;
    private String lastRow = "(none yet)";
    private String status = "";

    public void update(Gamepad gamepad, double distanceIn, double hoodPos, double shooterFraction,
                       double targetTps, double measuredTps, double intakePower,
                       boolean shooterOn, Telemetry telemetry) {
        boolean btn = gamepad.start;
        if (btn && !lastBtn) {
            if (Double.isNaN(distanceIn)) {
                status = "NOT LOGGED: no tag in view";
            } else if (!shooterOn) {
                status = "NOT LOGGED: shooter is off";
            } else {
                String row = String.format(Locale.US, "%.2f,%.3f,%.3f,%.0f,%.0f,%.3f",
                        distanceIn, hoodPos, shooterFraction, targetTps, measuredTps, intakePower);
                try {
                    boolean newFile = !file.exists();
                    FileWriter w = new FileWriter(file, true);
                    if (newFile) w.write("distance_in,hood_pos,shooter_fraction,target_tps,measured_tps,intake_power\n");
                    w.write(row + "\n");
                    w.close();
                    logged++;
                    lastRow = row;
                    status = "LOGGED #" + logged;
                } catch (IOException e) {
                    status = "WRITE FAILED: " + e.getMessage();
                }
            }
        }
        lastBtn = btn;

        telemetry.addLine("---- SHOT DATA (gamepad2 START = log a made shot) ----");
        telemetry.addData("Distance", Double.isNaN(distanceIn) ? "no tag" : String.format("%.1f in", distanceIn));
        telemetry.addData("Hood", "%.3f", hoodPos);
        telemetry.addData("Shooter", "%.2f of max  (%.0f / %.0f ticks/s)", shooterFraction, measuredTps, targetTps);
        telemetry.addData("Intake", "%.2f", intakePower);
        telemetry.addData("Log", "%s   (%d this run)", status, logged);
        telemetry.addData("Last row", lastRow);
    }
}