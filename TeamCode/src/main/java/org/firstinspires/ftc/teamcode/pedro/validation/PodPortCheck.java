package org.firstinspires.ftc.teamcode.pedro.validation;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

/**
 * POD PORT CHECK - which drive-motor encoder port is the forward pod / strafe pod, which way each
 * counts, and how many ticks per inch. Read only: nothing in Constants is changed.
 *
 * Uses Constants.create() so the counts are read exactly like Pedro reads them (motor directions
 * from drivetrainConfig applied), and shows the pose Pedro computes from the CURRENT localizerConfig.
 * The robot is NOT driven - you push it by hand.
 *
 * STEPS (gamepad1), robot on the field tiles, push along a tile seam:
 *   A   zero everything (pose 0,0,0 + counts)
 *   push the robot exactly PUSH_INCHES straight FORWARD (24 in = 1 tile), no turning
 *   X   record the FORWARD push
 *   A   zero again
 *   push the robot exactly PUSH_INCHES straight LEFT (robot's left), no turning
 *   Y   record the LEFT push
 *   -> telemetry shows the forward pod port, strafe pod port, direction to use, ticks/in,
 *      and whether the current Constants pose agreed (x +PUSH forward, y +PUSH left).
 */
@TeleOp(name = "Pod Port Check", group = "Validation")
public class PodPortCheck extends LinearOpMode {

    public static double PUSH_INCHES = 24.0;

    private static final String[] PORTS = {"fl", "fr", "bl", "br"};
    private final DcMotorEx[] motors = new DcMotorEx[PORTS.length];
    private final int[] zero = new int[PORTS.length];
    private int[] fwdDelta = null, leftDelta = null;
    private Pose fwdPose = null, leftPose = null;
    private boolean lastA, lastX, lastY;

    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);   // sets motor directions like Pedro
        for (int i = 0; i < PORTS.length; i++) {
            motors[i] = hardwareMap.get(DcMotorEx.class, PORTS[i]);
        }
        follower.setPose(new Pose(0, 0, 0));
        zeroCounts();

        telemetry.addLine("Pod Port Check - press START, then follow the steps on screen.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            follower.update();
            Pose p = follower.pose();

            if (gamepad1.a && !lastA) {
                follower.setPose(new Pose(0, 0, 0));
                zeroCounts();
            }
            if (gamepad1.x && !lastX) {
                fwdDelta = deltas();
                fwdPose = p;
            }
            if (gamepad1.y && !lastY) {
                leftDelta = deltas();
                leftPose = p;
            }
            lastA = gamepad1.a;
            lastX = gamepad1.x;
            lastY = gamepad1.y;

            show(p);
        }
    }

    private void zeroCounts() {
        for (int i = 0; i < PORTS.length; i++) zero[i] = motors[i].getCurrentPosition();
    }

    private int[] deltas() {
        int[] d = new int[PORTS.length];
        for (int i = 0; i < PORTS.length; i++) d[i] = motors[i].getCurrentPosition() - zero[i];
        return d;
    }

    /** Port with the biggest |count change|, skipping one port (or -1). */
    private static int biggest(int[] d, int skip) {
        int best = -1;
        for (int i = 0; i < d.length; i++) {
            if (i == skip) continue;
            if (best < 0 || Math.abs(d[i]) > Math.abs(d[best])) best = i;
        }
        return best;
    }

    private void show(Pose p) {
        int[] now = deltas();
        telemetry.addLine("A zero | push FORWARD " + PUSH_INCHES + " in -> X | A zero | push LEFT " + PUSH_INCHES + " in -> Y");
        telemetry.addData("Live counts since A", "fl %d  fr %d  bl %d  br %d", now[0], now[1], now[2], now[3]);
        telemetry.addData("Pose (current Constants)", "x %.2f  y %.2f  h %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addLine();

        int fwdPort = -1;
        if (fwdDelta != null) {
            fwdPort = biggest(fwdDelta, -1);
            int d = fwdDelta[fwdPort];
            telemetry.addLine("---- FORWARD push ----");
            telemetry.addData("counts", "fl %d  fr %d  bl %d  br %d", fwdDelta[0], fwdDelta[1], fwdDelta[2], fwdDelta[3]);
            telemetry.addData("FORWARD POD (xPodName)", "\"%s\"  direction %s", PORTS[fwdPort], d > 0 ? "Encoder.FORWARD" : "Encoder.REVERSE");
            telemetry.addData("forwardTicksToInches", fmt(PUSH_INCHES / Math.abs(d)) + "   (" + Math.abs(d) / PUSH_INCHES + " ticks/in)");
            telemetry.addData("Constants pose said", "x %.2f (want +%.0f)  y %.2f (want 0)  %s", fwdPose.x(), PUSH_INCHES, fwdPose.y(),
                    Math.abs(fwdPose.x() - PUSH_INCHES) < 1 ? "OK" : "WRONG");
        }
        if (leftDelta != null) {
            int strafePort = biggest(leftDelta, fwdPort);
            int d = leftDelta[strafePort];
            telemetry.addLine("---- LEFT push ----");
            telemetry.addData("counts", "fl %d  fr %d  bl %d  br %d", leftDelta[0], leftDelta[1], leftDelta[2], leftDelta[3]);
            telemetry.addData("STRAFE POD (yPodName)", "\"%s\"  direction %s", PORTS[strafePort], d > 0 ? "Encoder.FORWARD" : "Encoder.REVERSE");
            telemetry.addData("strafeTicksToInches", fmt(PUSH_INCHES / Math.abs(d)) + "   (" + Math.abs(d) / PUSH_INCHES + " ticks/in)");
            telemetry.addData("Constants pose said", "y %.2f (want +%.0f)  x %.2f (want 0)  %s", leftPose.y(), PUSH_INCHES, leftPose.x(),
                    Math.abs(leftPose.y() - PUSH_INCHES) < 1 ? "OK" : "WRONG");
        }
        if (fwdDelta != null && leftDelta != null) {
            telemetry.addLine();
            telemetry.addLine("Direction rule: the pod must count UP when the robot goes forward (x) / left (y).");
            telemetry.addLine("If 'Constants pose said' is OK for both, the pods + directions in Constants are right.");
        }
        telemetry.update();
    }

    private static String fmt(double v) {
        return String.format(Locale.US, "%.10e", v);
    }
}
