package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Shows how long each loop takes and which part takes the most. Updates once a second. */
public class LoopProfiler {
    private final String[] names;
    private final long[] total;
    private long loopStart, last, windowStart, worst;
    private int loops;
    private String summary = "measuring...", parts = "";

    public LoopProfiler(String... names) {
        this.names = names;
        total = new long[names.length];
    }

    /** Call at the top of every loop. */
    public void start() {
        long now = System.nanoTime();
        if (windowStart == 0) windowStart = now;
        else worst = Math.max(worst, now - loopStart);
        if (now - windowStart >= 1_000_000_000L && loops > 0) {
            summary = String.format("avg %.1f ms, worst %.1f ms", (now - windowStart) / 1e6 / loops, worst / 1e6);
            StringBuilder b = new StringBuilder();
            for (int i = 0; i < names.length; i++) {
                b.append(String.format("%s %.1f  ", names[i], total[i] / 1e6 / loops));
                total[i] = 0;
            }
            parts = b.toString();
            windowStart = now;
            worst = 0;
            loops = 0;
        }
        loopStart = last = now;
        loops++;
    }

    /** Call right after part i finishes. */
    public void mark(int i) {
        long now = System.nanoTime();
        total[i] += now - last;
        last = now;
    }

    public void show(Telemetry telemetry) {
        telemetry.addData("Loop", summary);
        telemetry.addData("Loop parts (ms)", parts);
    }
}
