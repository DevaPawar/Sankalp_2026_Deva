package org.firstinspires.ftc.teamcode.simple;

import com.acmerobotics.dashboard.config.Config;

/*
 * ALL the turret tracking numbers, in one place (used by "TEST: Turret Tracking").
 *
 * Every value is "public static" so FTC Dashboard can show it (under "TurretSettings")
 * and you can change it while the robot is running.
 * Changes made on the Dashboard are LOST when the robot restarts - type good values in here.
 *
 * Positions are Pedro field inches (0..144). Angles are degrees, counter-clockwise +.
 */
@Config
public class TurretSettings {

    // ==================== ALLIANCE ====================
    public static boolean RED = true;              // true = RED hive, false = BLUE hive (dpad right / left)

    // ==================== HIVE (the target) ====================
    // change these and the turret starts tracking the new point right away
    public static double RED_HIVE_X = 55;         // MEASURE
    public static double RED_HIVE_Y = 57;
    public static double BLUE_HIVE_X = 12;         // MEASURE
    public static double BLUE_HIVE_Y = 136;

    // ==================== START POSE (Y resets the odometry here) ====================
    public static boolean USE_AUTO_END_POSE = true; // start from the auto's last pose if an auto ran before
    public static double RED_START_X = 56.3594;
    public static double RED_START_Y = 8.8984;
    public static double RED_START_HEADING = 0;
    public static double BLUE_START_X = 87.6406;   // MEASURE
    public static double BLUE_START_Y = 8.8984;
    public static double BLUE_START_HEADING = 0;

    // ==================== TURRET SERVO ====================
    public static double TURRET_FORWARD_POS = 0.90;  // servo position = turret forward = robot forward
    public static double TURRET_RANGE_DEG = 300;     // degrees the turret turns from servo 0 to 1
    public static boolean TURRET_REVERSED = false;   // flip if the turret turns the wrong way
    public static double TURRET_MIN_POS = 0.0;       // soft limits (wires / hard stops)
    public static double TURRET_MAX_POS = 1.0;

    // ==================== AIM ====================
    public static double AIM_TRIM_DEG = 0;         // constant turret offset if it's always a bit off
    public static double TURRET_OFFSET_X = 0;      // turret center, inches FORWARD of robot center
    public static double TURRET_OFFSET_Y = 0;      // turret center, inches LEFT of robot center
    public static double LOOKAHEAD_S = 0.05;       // aim where the robot will be this long from now (servo lag)

    // ==================== SHOOT WHILE MOVING ====================
    public static boolean SHOOT_ON_MOVE = true;    // B toggles
    public static double FLIGHT_TIME_S = 0.35;     // ball flight time to the hive (s)
    public static double FLIGHT_TIME_PER_INCH = 0; // + this much per inch of distance (0 = constant)
    public static double VELOCITY_SMOOTHING = 0.3; // 0..1 (1 = raw, lower = smoother)
    public static double MAX_LEAD_IN = 30;         // never lead more than this many inches

    // ==================== DRIVE ====================
    public static double DRIVE_SPEED = 1.0;
    public static double TURN_SPEED = 0.6;
}
