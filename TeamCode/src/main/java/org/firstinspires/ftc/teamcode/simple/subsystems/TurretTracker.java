package org.firstinspires.ftc.teamcode.simple.subsystems;

import static org.firstinspires.ftc.teamcode.simple.TurretSettings.*;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.opmodes.auto.BaseAuto;
import org.firstinspires.ftc.teamcode.simple.auto.SimpleBlueCloseAuto;
import org.firstinspires.ftc.teamcode.simple.auto.SimpleRedCloseAuto;

/*
 * TURRET TRACKER - keeps the turret on the RED / BLUE hive, ODOMETRY ONLY, with shoot while moving.
 * Used by "Simple TeleOp 3 + Turret Tracking" and "TEST: Turret Tracking".
 * All numbers: simple/TurretSettings (Dashboard "TurretSettings").
 *
 * Call update(follower.pose(), loopSeconds) every loop, after follower.update().
 *   1. velocity = smoothed pose change / time (field frame)
 *   2. predicted pose LOOKAHEAD_S ahead (covers servo lag)
 *   3. shoot while moving: aim at  hive - velocity * flightTime
 *        flightTime = FLIGHT_TIME_S + FLIGHT_TIME_PER_INCH * distance
 *   4. turret angle = angle from turret to aim point - robot heading + AIM_TRIM_DEG
 *   5. servo = TURRET_FORWARD_POS + angle / TURRET_RANGE_DEG, using whichever of angle / angle +-360
 *      fits inside the limits and is closest to where the turret is now
 */
public class TurretTracker {

    private final Servo turret1, turret2;

    public boolean tracking = false;          // false = turret forward

    // odometry velocity, field frame (in/s, rad/s)
    public double vx = 0, vy = 0, omega = 0;
    private Pose lastPose = null;

    // last result, for telemetry
    public double aimX, aimY, distance, flightTime, turretDeg;
    public double pos = Double.NaN;          // last servo position sent (NaN = nothing sent yet)

    public TurretTracker(Servo turret1, Servo turret2) {
        this.turret1 = turret1;
        this.turret2 = turret2;
    }

    // ==================== POSES ====================

    public static double hiveX() { return RED ? RED_HIVE_X : BLUE_HIVE_X; }
    public static double hiveY() { return RED ? RED_HIVE_Y : BLUE_HIVE_Y; }

    /** The alliance START pose from TurretSettings. */
    public static Pose startPose() {
        return RED
                ? new Pose(RED_START_X, RED_START_Y, Math.toRadians(RED_START_HEADING))
                : new Pose(BLUE_START_X, BLUE_START_Y, Math.toRadians(BLUE_START_HEADING));
    }

    /** Where the last auto ended (if USE_AUTO_END_POSE and one ran), otherwise startPose(). */
    public static Pose initialPose() {
        if (USE_AUTO_END_POSE) {
            Pose auto = RED ? SimpleRedCloseAuto.endPose : SimpleBlueCloseAuto.endPose;
            if (auto == null) auto = BaseAuto.lastPose;
            if (auto != null) return auto;
        }
        return startPose();
    }

    /** Call after follower.setPose(...) so the jump isn't read as speed. */
    public void resetVelocity() {
        lastPose = null;
        vx = vy = omega = 0;
    }

    // ==================== EVERY LOOP ====================

    public void update(Pose pose, double dt) {
        updateVelocity(pose, dt);
        setTurret(tracking ? aim(pose) : TURRET_FORWARD_POS);
    }

    /** Turret straight forward (e.g. at init). */
    public void forward() {
        setTurret(TURRET_FORWARD_POS);
    }

    /** 1. Field velocity from odometry only. */
    private void updateVelocity(Pose pose, double dt) {
        if (lastPose != null && dt > 1e-4) {
            double k = Range.clip(VELOCITY_SMOOTHING, 0, 1);
            vx += k * ((pose.x() - lastPose.x()) / dt - vx);
            vy += k * ((pose.y() - lastPose.y()) / dt - vy);
            omega += k * (AngleUnit.normalizeRadians(pose.heading() - lastPose.heading()) / dt - omega);
        }
        lastPose = pose;
    }

    /** Steps 2-5: servo position that points the turret at the hive. */
    private double aim(Pose pose) {
        // 2. where the robot will be LOOKAHEAD_S from now
        double heading = pose.heading() + omega * LOOKAHEAD_S;
        double x = pose.x() + vx * LOOKAHEAD_S;
        double y = pose.y() + vy * LOOKAHEAD_S;

        // turret center on the field
        double cos = Math.cos(heading), sin = Math.sin(heading);
        double tx = x + TURRET_OFFSET_X * cos - TURRET_OFFSET_Y * sin;
        double ty = y + TURRET_OFFSET_X * sin + TURRET_OFFSET_Y * cos;

        // 3. shoot while moving (twice, flight time depends on distance)
        aimX = hiveX();
        aimY = hiveY();
        distance = Math.hypot(aimX - tx, aimY - ty);
        flightTime = 0;
        if (SHOOT_ON_MOVE) {
            for (int i = 0; i < 2; i++) {
                flightTime = FLIGHT_TIME_S + FLIGHT_TIME_PER_INCH * distance;
                double leadX = vx * flightTime, leadY = vy * flightTime;
                double lead = Math.hypot(leadX, leadY);
                if (lead > MAX_LEAD_IN) {
                    leadX *= MAX_LEAD_IN / lead;
                    leadY *= MAX_LEAD_IN / lead;
                }
                aimX = hiveX() - leadX;
                aimY = hiveY() - leadY;
                distance = Math.hypot(aimX - tx, aimY - ty);
            }
        }

        // 4. turret angle relative to the robot (0 = robot forward, + = left)
        double fieldDeg = Math.toDegrees(Math.atan2(aimY - ty, aimX - tx));
        turretDeg = AngleUnit.normalizeDegrees(fieldDeg - Math.toDegrees(heading) + AIM_TRIM_DEG);

        // 5. angle -> servo, picking the reachable wrap closest to the current position
        double current = Double.isNaN(pos) ? TURRET_FORWARD_POS : pos;
        double best = Double.NaN;
        for (double a : new double[]{turretDeg, turretDeg - 360, turretDeg + 360}) {
            double p = angleToPos(a);
            if (p < TURRET_MIN_POS || p > TURRET_MAX_POS) continue;
            if (Double.isNaN(best) || Math.abs(p - current) < Math.abs(best - current)) best = p;
        }
        return Double.isNaN(best) ? angleToPos(turretDeg) : best;   // unreachable -> clipped to the limit
    }

    private static double angleToPos(double robotDeg) {
        return TURRET_FORWARD_POS + (TURRET_REVERSED ? -robotDeg : robotDeg) / TURRET_RANGE_DEG;
    }

    /** Both servos, clipped to the limits. Only sent when it changes (each write is a hub call). */
    private void setTurret(double p) {
        p = Range.clip(p, TURRET_MIN_POS, TURRET_MAX_POS);
        if (Math.abs(p - pos) < 1e-4) return;
        turret1.setPosition(p);
        turret2.setPosition(p);
        pos = p;
    }

    public boolean atLimit() {
        return pos <= TURRET_MIN_POS + 1e-6 || pos >= TURRET_MAX_POS - 1e-6;
    }

    // ==================== TELEMETRY ====================

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("TURRET", "%s  |  %s  |  shoot on move %s",
                tracking ? "TRACKING" : "FORWARD", RED ? "RED" : "BLUE", SHOOT_ON_MOVE ? "ON" : "OFF");
        telemetry.addData("Hive / aim point", "%.1f, %.1f / %.1f, %.1f", hiveX(), hiveY(), aimX, aimY);
        telemetry.addData("Distance (in) / flight (s)", "%.1f / %.2f", distance, flightTime);
        telemetry.addData("Velocity (in/s, deg/s)", "%.1f, %.1f, %.0f", vx, vy, Math.toDegrees(omega));
        telemetry.addData("Turret angle / servo", "%.1f deg / %.4f%s",
                turretDeg, pos, tracking && atLimit() ? "  AT LIMIT" : "");
    }
}
