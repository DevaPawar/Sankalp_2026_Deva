package org.firstinspires.ftc.teamcode.simple1;

import com.acmerobotics.dashboard.config.Config;

/*
 * simple1 - ALL numbers for Simple TeleOp 6, in one place (FTC Dashboard: "Globals").
 *
 * simple1 is fully separate from simple/: changing a value here does NOT change TeleOp 3/4/5
 * or the autos, and changing SimpleSettings does NOT change this.
 * Starting values were copied from SimpleSettings on 2026-11-28 (incl. the new flap 0.5 / 0.84).
 * Dashboard changes are LOST on restart - type good values in here.
 */
@Config
public class Globals {

    // ==================== DRIVE ====================
    public static double STRAFE_SPEED = 1.0;
    public static double TURN_SPEED = 0.6;

    // ==================== INTAKE + FEEDER (intake pulls IN with NEGATIVE power) ====================
    public static double INTAKE_POWER = 1.0;        // cycle: intaking
    public static double FEEDER_POWER = 0.7;
    public static double SHOOT_INTAKE_POWER = 1.0;  // feed sequence: pushing pollen into the shooter
    public static double SHOOT_FEEDER_POWER = 0.95;
    public static double REVERSE_POWER = 0.6;       // X held
    public static double PURGE_POWER = 1.0;         // dpad right
    public static double SLOW_INTAKE_POWER = 0.5;   // TeleOp 7 shooting step (INTAKE.SLOW)
    public static double SLOW_FEEDER_POWER = 0.5;   // TeleOp 7 shooting step (FEEDER.SLOW)

    // ==================== SHOOTER ====================
    public static boolean SHOOTER1_REVERSED = false;
    public static boolean SHOOTER2_REVERSED = true;
    // net encoder signs that simple/ ended up with (SHOOTER*_ENCODER_REVERSED + its extra minus on shooter2)
    public static boolean SHOOTER1_ENCODER_REVERSED = false;   // wiring fixed 2026-11-28: raw velocity is now positive
    public static boolean SHOOTER2_ENCODER_REVERSED = false;

    public static double SHOOTER_VELOCITY = 1110;     // ticks/s (TELE_POLLEN_VELOCITY)
    public static double SHOOTER1_kP = 0.001, SHOOTER1_kI = 0, SHOOTER1_kD = 0, SHOOTER1_kF = 0.00038;
    public static double SHOOTER2_kP = 0.001, SHOOTER2_kI = 0, SHOOTER2_kD = 0, SHOOTER2_kF = 0.0003765;
    public static double SHOOTER_I_MAX = 0.2;
    public static double SHOOTER_READY_TOL = 15;      // ticks/s = "at speed"
    public static boolean SHOOTER_VOLTAGE_COMP = true;
    public static double NOMINAL_VOLTAGE = 12.0;

    // ==================== SHOOTER - TELEOP 7 (hub / internal velocity PIDF) ====================
    // Hub PIDF units (REV hub): F = 32767 / max ticks per second.  goBILDA 6000 rpm = 28 ticks/rev
    // -> ~2800 ticks/s at full power -> F ~ 11.7. Start: P = 0.1 * F, I = 0.1 * P, D = 0.
    // shooter1 and shooter2 drive 2 DIFFERENT flywheels -> each has its own target + PIDF.
    // Tune in TeleOp 7 (Dashboard "Globals"), changes are sent to the hub right away.
    // Start values (2026-11-28, MAX mode: shooter1 2900, shooter2 2800 t/s): kF 11.30, kP 1.13, kI 0.113, kD 0.
    // shooter1
    public static double SHOOTER7_1_VELOCITY = 1100;   // ticks/s
    public static double SHOOTER7_1_kP = 40;//1.13;
    public static double SHOOTER7_1_kI = 00;//0.113;
    public static double SHOOTER7_1_kD = 0.1;//0.0;
    public static double SHOOTER7_1_kF = 12.5;//11.30;
    // shooter2
    public static double SHOOTER7_2_VELOCITY = 1100;   // ticks/s
    public static double SHOOTER7_2_kP = 40;//1.13;
    public static double SHOOTER7_2_kI = 00;//0.113;
    public static double SHOOTER7_2_kD = 0.1;//0.0;
    public static double SHOOTER7_2_kF = 12.5;//11.30;
    // which motor uses the HUB PID. A motor whose encoder counts the opposite way to the motor
    // can NOT use it (the hub would run it away to full power) - check with the tuner (CHECK mode).
    // false = that motor uses our own software PIDF (SHOOTER1_k* / SHOOTER2_k* above) at its SHOOTER7_n_VELOCITY.
    public static boolean SHOOTER7_1_HUB_PID = true;   // shooter1: wiring fixed 2026-11-28, encoder now agrees
    public static boolean SHOOTER7_2_HUB_PID = true;   // shooter2: encoder agrees with the motor
    public static double SHOOTER7_RUNAWAY_TPS = 150;   // hub PID on + reading this far BACKWARDS ...
    public static double SHOOTER7_RUNAWAY_S = 0.3;     // ... this long -> that motor switches to software PIDF

    // ==================== SHOOTER - TELEOP 8 (kS + kV + kP + kD, voltage comp, boost) ====================
    // power = [kS*sign(target) + kV*target + kP*error - kD*d(velocity)/dt] * (NOMINAL_V / battery V)
    // 2 different flywheels -> own numbers per shooter. Tune in TeleOp 8 (Dashboard "Globals").
    // kV start = 1 / max ticks/s (MAX mode 2026-11-28: shooter1 2900, shooter2 2800).
    // shooter1
    public static double SHOOTER8_1_VELOCITY = 1070;     // ticks/s
    public static double SHOOTER8_1_kS = 0.05;           // power, just overcomes friction
    public static double SHOOTER8_1_kV = 0.000325;    // power per ticks/s  (log 2026-11-29: hold 1200 at ~0.43 power -> 0.000320-0.000326)
    public static double SHOOTER8_1_kP = 0.0015;      // power per ticks/s of error  (was 0.0005: too weak, max 0.6 power in a 300 t/s dip)
    public static double SHOOTER8_1_kD = 0.0;         // power per ticks/s^2 (0.000005 did nothing - add only if it rings)
    public static boolean SHOOTER8_1_BOOST_ENABLED = true;   // full power in the shot dip (recovery was ~0.5 s)
    public static double SHOOTER8_1_BOOST_ENTER = 100;   // ticks/s below target -> boost ON (log 06:16: 80 also caught small dips)
    public static double SHOOTER8_1_BOOST_EXIT = 70;     // ticks/s below target -> boost OFF (30 overshot to 1300-1440: ~1 loop lag)
    public static double SHOOTER8_1_BOOST_POWER = 0.80;  // power while boosting (was 1.0)
    // shooter2
    public static double SHOOTER8_2_VELOCITY = 1070 ;     // ticks/s
    public static double SHOOTER8_2_kS = 0.05;           // power
    public static double SHOOTER8_2_kV = 0.000325;    // power per ticks/s  (log 2026-11-29: hold 1200 at ~0.43 power -> 0.000320-0.000326)
    public static double SHOOTER8_2_kP = 0.0015;      // power per ticks/s of error  (was 0.0005: too weak, max 0.6 power in a 300 t/s dip)
    public static double SHOOTER8_2_kD = 0.0;         // power per ticks/s^2 (0.000005 did nothing - add only if it rings)
    public static boolean SHOOTER8_2_BOOST_ENABLED = true;   // full power in the shot dip (recovery was ~0.5 s)
    public static double SHOOTER8_2_BOOST_ENTER = 100;   // ticks/s below target -> boost ON (log 06:16: 80 also caught small dips)
    public static double SHOOTER8_2_BOOST_EXIT = 70;     // ticks/s below target -> boost OFF (30 overshot to 1300-1440: ~1 loop lag)
    public static double SHOOTER8_2_BOOST_POWER = 0.80;  // power while boosting (was 1.0)
    // shared
    public static double SHOOTER8_D_FILTER = 0.3;        // 0..1 low-pass on the derivative (1 = raw)
    public static boolean SHOOTER8_VOLTAGE_COMP = true;
    public static double SHOOTER8_NOMINAL_VOLTAGE = 12.5; // volts the kS / kV were tuned at
    public static double SHOOTER8_VOLTAGE_FILTER = 0.1;  // 0..1 low-pass on battery voltage
    public static double SHOOTER8_READY_TOL = 40;        // ticks/s: |error| under this = at speed ("Shooter Ready")
    public static double SHOOTER8_DROP_DETECT = 60;      // ticks/s: error over this after being ready = a shot

    // ==================== SERVOS ====================
    public static double FLAP_OPEN = 0.5;     // pollen can pass into the shooter
    public static double FLAP_CLOSE = 0.85;   // feeder blocked
    public static double SERVO2_OPEN = 0.72;
    public static double SERVO2_CLOSE = 0.0;
    public static double HOOD_POS = 0.27;    // HOOD_POLLEN_POS
    public static double HOOD2_TRIM = 0.0;
    public static double ADJUST_POS = 0.7584; // ADJUST_POLLEN_POS
    public static double TURRET_POS = 0.5;  // TELE_TURRET_POS
    public static double TURRET7_POS = 0.5;   // TeleOp 7 (sent once, again only if this value changes)

    // ==================== BEAMS ====================
    public static boolean B1_BROKEN_WHEN_LOW = true;
    public static boolean B2_BROKEN_WHEN_LOW = true;
    public static boolean B3_BROKEN_WHEN_LOW = true;
    public static boolean B4_BROKEN_WHEN_LOW = true;   // b4 added 2026-11-29 (same type as b1-b3 - flip if it reads backwards)

    // ==================== CYCLE (shared by TeleOp 6 and TeleOp 7) ====================
    // TeleOp 6 uses 3 beams (b1 + b2 + b3), TeleOp 7 uses all 4 (b1 + b2 + b3 + b4).
    public static double ALL_BROKEN_S = 0.07;      // all beams broken this long = FULL, intake + feeder OFF  (TeleOp 6: b1-b3, TeleOp 7: b1-b4)
    public static double FEED_DELAY_S = 0.15;      // shot: flap opens, feeding starts this much later  (both)
    public static double CLEAR_S = 0.5;            // shot ends when all beams are clear this long  (TeleOp 6: b1-b3, TeleOp 7: b1-b4)
    public static double SHOT_MAX_S = 2.0;         // shot ends anyway after this long, even with pollen inside  (both)
    public static boolean AUTO_NEXT_CYCLE = true;  // after a shot start intaking by itself  (both)

    // ==================== AUTONOMOUS (simple1/auto: Red / Blue Close Auto V7) ====================
    // Shooter = TeleOp 7 hub PIDF (SHOOTER7_*). Intake / shot use the same beam rules as TeleOp 7
    // (ALL_BROKEN_S, FEED_DELAY_S, CLEAR_S, SHOT_MAX_S above, SLOW feed powers).
    public static double AUTO_TURRET_PRELOAD = 0.5;      // turret for the preload shot   (0.5 = front, measure the real aim)
    public static double AUTO_TURRET_FLOWER = 0.5;       // turret at the flower position (0.5 = front, measure the real aim)
    public static double AUTO_SPINUP_TIMEOUT_S = 1.0;    // shoot anyway if the flywheels aren't at speed by then
    public static double AUTO_GARDEN_INTAKE_S = 2.0;     // garden: keep intaking after the path until all 4 beams, at most this long
    public static double AUTO_FLOWER_INTAKE_S = 2.5;     // flower: intake until all 4 beams, at most this long
    public static double AUTO_SERVO2_DOWN_WAIT_S = 0.3;  // wait after servo2 goes down before intaking at the flower
    public static double AUTO_PATH_TIMEOUT_S = 4.0;      // a path is cut off after this long (robot stuck)
}
