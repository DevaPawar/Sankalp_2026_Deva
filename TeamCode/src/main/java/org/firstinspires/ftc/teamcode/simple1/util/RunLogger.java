package org.firstinspires.ftc.teamcode.simple1.util;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/*
 * Small CSV logger for tuning runs. Writes to the Control Hub:
 *     /sdcard/FIRST/logs/<prefix>_<yyyyMMdd_HHmmss>.csv
 * Get it with Android Studio -> Device Explorer -> sdcard/FIRST/logs (right click -> Save As).
 *
 * Line types (first column):
 *   #   comment / settings
 *   H   column names for the S lines
 *   S   one sample (every loop)
 *   E   an event (button, state change, shot ...) at the moment it happens
 *
 * Buffered; flushed every FLUSH_MS and on close(), so a crash loses at most ~1 s.
 * Never throws: if the file can't be written, logging just turns itself off (see error).
 */
public class RunLogger {

    private static final double FLUSH_MS = 1000;

    private BufferedWriter out;
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime flushTimer = new ElapsedTime();
    public final String fileName;
    public String error = null;
    public int lines = 0;

    public RunLogger(String prefix) {
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        fileName = prefix + "_" + stamp + ".csv";
        try {
            File dir = new File(AppUtil.ROOT_FOLDER, "logs");
            //noinspection ResultOfMethodCallIgnored
            dir.mkdirs();
            out = new BufferedWriter(new FileWriter(new File(dir, fileName)));
        } catch (IOException e) {
            out = null;
            error = e.getMessage();
        }
        clock.reset();
        flushTimer.reset();
    }

    public boolean isOpen() {
        return out != null;
    }

    /** Milliseconds since the logger was created (same clock for S and E lines). */
    public long ms() {
        return (long) clock.milliseconds();
    }

    public void comment(String text) {
        write("# " + text);
    }

    public void header(String columns) {
        write("H," + columns);
    }

    /** One sample line: "S,<ms>,<values>". */
    public void sample(String values) {
        write("S," + ms() + "," + values);
    }

    /** One event line: "E,<ms>,<text>". */
    public void event(String text) {
        write("E," + ms() + "," + text);
    }

    private void write(String line) {
        if (out == null) return;
        try {
            out.write(line);
            out.newLine();
            lines++;
            if (flushTimer.milliseconds() >= FLUSH_MS) {
                out.flush();
                flushTimer.reset();
            }
        } catch (IOException e) {
            error = e.getMessage();
            close();
        }
    }

    public void close() {
        if (out == null) return;
        try {
            out.flush();
            out.close();
        } catch (IOException ignored) {
        }
        out = null;
    }
}
