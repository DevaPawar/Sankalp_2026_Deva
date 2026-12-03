package org.firstinspires.ftc.teamcode.simple;

import com.acmerobotics.dashboard.config.Config;

/*
 * ALL the numbers the robot uses, in one place.
 *
 * Every value is "public static" so FTC Dashboard can show it (under "SimpleSettings")
 * and you can change it while the robot is running.
 * Changes made on the Dashboard are LOST when the robot restarts - type good values in here.
 *
 * These start as a copy of final_Globals (the old code). Changing a value here does NOT
 * change the old code, and changing final_Globals does NOT change this code.
 */
@Config
public class SimpleSettings {

    // ==================== DRIVE ====================
    public static double StrafeSpeed = 1;      // left stick x (strafe) multiplier
    public static double turnSpeed = 0.6;      // right stick x (turn) multiplier

    // ==================== INTAKE + FEEDER ====================
    // the intake pulls pieces IN with NEGATIVE power
    public static double INTAKE_POWER = 1;       // A: intake on (also used while shooting)
    public static double FEEDER_POWER = 0.7 ;       // A: feeder on (also used while shooting)
    public static double SHOOT_INTAKE_POWER = 1 ;       // A: feeder on (also used while shooting)
    public static double SHOOT_FEEDER_POWER = 0.95 ;       // A: feeder on (also used while shooting)
    public static double REVERSE_POWER = 0.6;      // X held: intake + feeder backwards
    public static double FULL_SPEED_POWER = 1.0;   // dpad right: full speed feed

    // ==================== SHOOTER MOTORS ====================
    public static boolean SHOOTER1_REVERSED = false;          // motor direction
    public static boolean SHOOTER2_REVERSED = true;
    public static boolean SHOOTER1_ENCODER_REVERSED = true;   // flip if the velocity reads negative
    public static boolean SHOOTER2_ENCODER_REVERSED = true;

    // ==================== SHOOTER SPEED (ticks per second) ====================
    // TeleOp
    public static double TELE_POLLEN_VELOCITY = 1110;
    public static double TELE_NECTAR_VELOCITY = 1210;
    // Autonomous
    public static double AUTO_POLLEN_VELOCITY = 1110;
    public static double AUTO_NECTAR_VELOCITY = 1200;

    // ==================== SHOOTER PIDF ====================
    // power = kP * error + kI * (error added up over time) + kD * (how fast error changes) + kF * target
    // shooter1, POLLEN
    public static double SHOOTER_POLLEN_VELOCITY = 1100;  // ticks/s
    public static double POLLEN_kP = 0.001;
    public static double POLLEN_kI = 0.0;
    public static double POLLEN_kD = 0.00000;
    public static double POLLEN_kF = 0.00038;             // ~1 / (max ticks/s at full power)
    // NECTAR
    public static double SHOOTER_NECTAR_VELOCITY = 1150;  // ticks/s
    public static double NECTAR_kP = 0.001;
    public static double NECTAR_kI = 0.0;
    public static double NECTAR_kD = 0.0;
    public static double NECTAR_kF = 0.00038;
    // shooter2's own kP / kF for OUR PIDF (FinalShooterPIDFSubsystem) - POLLEN_k* / NECTAR_k* above are shooter1,
    // kI / kD stay shared per mode
    public static double POLLEN2_kP = 0.001;
    public static double POLLEN2_kF = 0.0003765;
    public static double NECTAR2_kP = 0.001;
    public static double NECTAR2_kF = 0.00038;

    public static double SHOOTER_I_MAX = 0.2;          // the kI part never adds more power than this
    public static double SHOOTER_READY_TOL = 15;       // within this many ticks/s of the target = "AT SPEED"
    public static boolean SHOOTER_VOLTAGE_COMP = true; // give more power when the battery is low
    public static double NOMINAL_VOLTAGE = 12.0;

    // ==================== HOOD (2 servos facing each other) ====================
    public static double HOOD_POLLEN_POS = 0.285;
    public static double HOOD_NECTAR_POS = 0.252;
    public static double HOOD_MIN_POS = 0.0;
    public static double HOOD_MAX_POS = 1.0;
    public static double HOOD2_TRIM = 0.0;            // small fix for hood2 if the two servos don't line up

    // ==================== ADJUST SERVO ====================
    public static double ADJUST_POLLEN_POS = 0.7584;
    public static double ADJUST_NECTAR_POS = 0.8514;
    public static double ADJUST_MIN_POS = 0.0;
    public static double ADJUST_MAX_POS = 1.0;

    // ==================== FLAP + SERVO2 ====================
    public static double flapOpen =0.5;// 0.1;
    public static double flapClose = 0.84;//0.7767;
    public static double servo2Open = 0.72;
    public static double servo2Close = 0.0;

    // ==================== TURRET (held still in TeleOp) ====================
    public static double TELE_TURRET_POS = 0.900;
    public static double TURRET_MIN_POS = 0.0;
    public static double TURRET_MAX_POS = 1.0;

    // ==================== SENSORS ====================
    public static boolean B1_BROKEN_WHEN_LOW = true;       // beam broken = getState() is false
    public static boolean B2_BROKEN_WHEN_LOW = true;
    public static boolean B3_BROKEN_WHEN_LOW = true;
    public static boolean LIMIT1_PRESSED_WHEN_LOW = true;  // switch pressed = getState() is false
    public static boolean LIMIT2_PRESSED_WHEN_LOW = true;
    public static long WATCHER_SLEEP_MS = 2;               // sensor thread waits this long between reads

    // ==================== RAMP FULL ====================
    public static double RAMP_FULL_S = 0.07;   // b1 + b2 + b3 broken this long -> intake off, shooter on

    // ==================== SHOOTING (LB) ====================
    public static double SHOOT_REVERSE_S = 0.1;        // step 1: feeder goes backwards this long...
    public static double SHOOT_REVERSE_POWER = 0.05;   // ...at this power
    public static double SHOOT_FEED_DELAY_S = 0.3;     // step 2: feeding starts this long after LB
    public static double SHOOT_FLAP_CLOSE_S = 3;       // the shot ends + flap closes this long after LB (0 = never)

    // ==================== POLLEN / NECTAR MODE ====================
    public static double NECTAR_DETECT_MS = 20;        // both limit switches pressed this long = nectar arrived
    public static double NECTAR_CLEAR_S = 0.25;        // both released this long = nectar is gone
    public static double POLLEN_ADJUST_DELAY_S = 0.2;  // going back to POLLEN: servos move this much later
    public static double ADJUST_MOVE_S = 0.15;         // feeding waits this long after the servos move
    public static double NECTAR_INTERVAL_S = 0.15;     // feeding waits this long each time a nectar hits both switches

    // ==================== POLLEN COUNT (b1) - only used in autonomous ====================
    public static double MIN_BREAK_MS = 10;            // beam broken shorter than this = noise, not a pollen
    public static double MIN_CLEAR_MS = 25;            // beam must be clear this long before the next pollen counts
    public static int FEEDER_STOP_COUNT = 3;           // at this count the feeder stops...
    public static double FEEDER_STOP_DELAY_MS = 1000;  // ...this long later
    public static int MAX_POLLEN = 4;                  // at this count intake + feeder stop, flap closes

    // ==================== AUTONOMOUS ====================
    public static double AUTO_TURRET_POS = 0.90;          // turret when shooting the preload
    public static double AUTO_TURRET_FLOWER_POS = 0.170;   // turret when shooting at the flower position
    public static double AUTO_SPINUP_TIMEOUT_S = 3;    // shoot anyway if the flywheel isn't at speed by then
    public static double AUTO_SHOT_TIMEOUT_S = 3.0;      // a shot never lasts longer than this
    public static double AUTO_PATH_TIMEOUT_S = 4.0;      // a path is cut off after this long (robot stuck)
    public static double AUTO_SETTLE_TIMEOUT_S = 1.0;    // wait at most this long for the robot to stop at a path end

    // Red Close Auto
    public static double FLAP_OPEN_WAIT_S = 0.2;        // wait after opening the flap before feeding
    public static double GARDEN_INTAKE_EXTRA_S = 2;    // keep intaking this long after the garden path
    public static double SERVO2_DOWN_WAIT_S = 0.3;       // wait after servo2 goes down before intaking
    public static double FLOWER_INTAKE_MAX_S = 2.5;      // flower intake runs until full, or at most this long
}
