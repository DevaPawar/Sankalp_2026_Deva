package org.firstinspires.ftc.teamcode.pedro.validation;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * TICKS PER INCH VALIDATION - checks forwardTicksToInches / strafeTicksToInches in Constants.
 * Read only: nothing is changed, copy the suggested averages into Constants yourself.
 *
 * You push the robot by hand a known distance (DISTANCE_INCHES, default 48 = 2 tiles) along a
 * tile seam, several times, forward and sideways. For every push it shows:
 *   - pod ticks (xPodName for FORWARD, yPodName for STRAFE, from Constants.localizerConfig)
 *   - the distance Pedro reported with the CURRENT Constants, and its error in %
 *   - the ticksToInches that would have given exactly DISTANCE_INCHES
 *   - sideways drift + heading change (a crooked push = a bad trial, delete it with B)
 * After the trials: average + spread of the suggested value -> paste into Constants.
 * Every trial is appended to /sdcard/FIRST/ticks_per_inch.csv
 *
 * Controls (gamepad1):
 *   Y           switch FORWARD <-> STRAFE (LEFT) mode
 *   A           zero (start a push from here)
 *   X           record the push (after moving exactly DISTANCE_INCHES)
 *   B           delete the last trial of this mode
 *   BACK        clear all trials
 * FORWARD = push straight ahead (+x). STRAFE = push to the robot's LEFT (+y).
 * Tips: push slowly with a straight edge against a tile seam, keep the robot from turning.
 */
@Config
@TeleOp(name = "Ticks Per Inch Validation", group = "Validation")
public class TicksPerInchValidation extends LinearOpMode {

    public static double DISTANCE_INCHES = 48.0;
    public static double MAX_HEADING_CHANGE_DEG = 2.0;   // warn if the push turned the robot more than this

    private static final int MAX_TRIALS = 10;

    private enum Mode { FORWARD, STRAFE }

    private Mode mode = Mode.FORWARD;
    private DcMotorEx xPod, yPod;
    private String xPodName, yPodName;
    private double fwdInUse, strafeInUse;

    private int zeroX, zeroY;
    private Pose zeroPose = new Pose(0, 0, 0);

    private final double[] fwdSuggested = new double[MAX_TRIALS];
    private final double[] strafeSuggested = new double[MAX_TRIALS];
    private int fwdCount = 0, strafeCount = 0;
    private String lastResult = "none yet";
    private boolean lastA, lastX, lastY, lastB, lastBack;

    private final File logFile = new File(AppUtil.ROOT_FOLDER, "ticks_per_inch.csv");

    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);
        xPodName = Constants.localizerConfig.xPodName.get();
        yPodName = Constants.localizerConfig.yPodName.get();
        fwdInUse = Constants.localizerConfig.forwardTicksToInches.get();
        strafeInUse = Constants.localizerConfig.strafeTicksToInches.get();
        xPod = hardwareMap.get(DcMotorEx.class, xPodName);
        yPod = hardwareMap.get(DcMotorEx.class, yPodName);

        follower.setPose(new Pose(0, 0, 0));
        follower.update();
        zero(follower);

        telemetry.addLine("Ticks Per Inch Validation");
        telemetry.addData("Pods", "forward \"%s\"  strafe \"%s\"", xPodName, yPodName);
        telemetry.addData("In use", "forward %.10e  strafe %.10e", fwdInUse, strafeInUse);
        telemetry.addLine("Press START, then A to zero and push " + DISTANCE_INCHES + " in.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            follower.update();
            Pose p = follower.pose();

            boolean a = gamepad1.a, x = gamepad1.x, y = gamepad1.y, b = gamepad1.b, back = gamepad1.back;
            if (y && !lastY) {
                mode = (mode == Mode.FORWARD) ? Mode.STRAFE : Mode.FORWARD;
                zero(follower);
            }
            if (a && !lastA) zero(follower);
            if (x && !lastX) record(p);
            if (b && !lastB) {
                if (mode == Mode.FORWARD && fwdCount > 0) fwdCount--;
                if (mode == Mode.STRAFE && strafeCount > 0) strafeCount--;
                lastResult = "last " + mode + " trial deleted";
            }
            if (back && !lastBack) {
                fwdCount = 0;
                strafeCount = 0;
                lastResult = "all trials cleared";
            }
            lastA = a;
            lastX = x;
            lastY = y;
            lastB = b;
            lastBack = back;

            show(p);
        }
    }

    private void zero(Follower follower) {
        follower.setPose(new Pose(0, 0, 0));
        zeroPose = new Pose(0, 0, 0);
        zeroX = xPod.getCurrentPosition();
        zeroY = yPod.getCurrentPosition();
    }

    private void record(Pose p) {
        boolean fwd = mode == Mode.FORWARD;
        int ticks = Math.abs(fwd ? xPod.getCurrentPosition() - zeroX : yPod.getCurrentPosition() - zeroY);
        double reported = fwd ? p.x() - zeroPose.x() : p.y() - zeroPose.y();
        double drift = fwd ? p.y() - zeroPose.y() : p.x() - zeroPose.x();
        double headingDeg = Math.toDegrees(normalize(p.heading() - zeroPose.heading()));

        if (ticks < 100) {
            lastResult = "NOT recorded - the pod barely moved (" + ticks + " ticks). Wrong mode?";
            return;
        }
        double suggested = DISTANCE_INCHES / ticks;
        double errPct = (reported - DISTANCE_INCHES) / DISTANCE_INCHES * 100;

        if (fwd) {
            if (fwdCount < MAX_TRIALS) fwdSuggested[fwdCount++] = suggested;
        } else {
            if (strafeCount < MAX_TRIALS) strafeSuggested[strafeCount++] = suggested;
        }

        String warn = Math.abs(headingDeg) > MAX_HEADING_CHANGE_DEG ? "  TURNED - consider B (delete)" : "";
        lastResult = String.format(Locale.US, "%s #%d: %d ticks, Pedro said %.2f in (%+.2f %%), drift %.2f in, turn %.1f deg -> %.10e%s",
                mode, fwd ? fwdCount : strafeCount, ticks, reported, errPct, drift, headingDeg, suggested, warn);
        log(mode.toString(), ticks, reported, errPct, drift, headingDeg, suggested, fwd ? fwdInUse : strafeInUse);
    }

    private void show(Pose p) {
        boolean fwd = mode == Mode.FORWARD;
        int liveTicks = fwd ? xPod.getCurrentPosition() - zeroX : yPod.getCurrentPosition() - zeroY;

        telemetry.addLine("=== Ticks Per Inch Validation ===");
        telemetry.addData("MODE (Y)", fwd ? "FORWARD - push straight ahead" : "STRAFE - push to the robot's LEFT");
        telemetry.addData("Distance", "%.1f in (Dashboard: DISTANCE_INCHES)", DISTANCE_INCHES);
        telemetry.addLine("A zero | push | X record | B delete last | BACK clear all");
        telemetry.addLine();
        telemetry.addData("Live pod ticks", "%d  (%s)", liveTicks, fwd ? xPodName : yPodName);
        telemetry.addData("Live pose", "x %.2f  y %.2f  h %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addLine();
        telemetry.addData("Last", lastResult);
        telemetry.addLine();
        summary("FORWARD", fwdSuggested, fwdCount, fwdInUse, "forwardTicksToInches");
        summary("STRAFE", strafeSuggested, strafeCount, strafeInUse, "strafeTicksToInches");
        telemetry.addData("Log", logFile.getPath());
        telemetry.update();
    }

    private void summary(String name, double[] values, int n, double inUse, String constantName) {
        if (n == 0) {
            telemetry.addData(name, "no trials yet   (in use %.10e)", inUse);
            return;
        }
        double sum = 0;
        for (int i = 0; i < n; i++) sum += values[i];
        double avg = sum / n;
        double var = 0;
        for (int i = 0; i < n; i++) var += (values[i] - avg) * (values[i] - avg);
        double spreadPct = n > 1 ? Math.sqrt(var / (n - 1)) / avg * 100 : 0;
        double changePct = (avg - inUse) / inUse * 100;
        telemetry.addData(name + " avg of " + n, "%.10e  (spread %.2f %%, vs in use %+.2f %%)", avg, spreadPct, changePct);
        telemetry.addData("  Constants", "c.%s.set(%s);", constantName, String.format(Locale.US, "%.10e", avg));
    }

    private void log(String mode, int ticks, double reported, double errPct, double drift,
                     double headingDeg, double suggested, double inUse) {
        boolean newFile = !logFile.exists();
        try (PrintWriter out = new PrintWriter(new FileWriter(logFile, true))) {
            if (newFile) {
                out.println("time,mode,distance_in,pod_ticks,pedro_reported_in,error_pct,cross_drift_in,heading_change_deg,"
                        + "suggested_ticks_to_inches,in_use_ticks_to_inches");
            }
            String time = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date());
            out.printf(Locale.US, "%s,%s,%.2f,%d,%.3f,%+.3f,%.3f,%.2f,%.10e,%.10e%n",
                    time, mode, DISTANCE_INCHES, ticks, reported, errPct, drift, headingDeg, suggested, inUse);
        } catch (IOException e) {
            lastResult += " (NOT SAVED: " + e.getMessage() + ")";
        }
    }

    private static double normalize(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}
