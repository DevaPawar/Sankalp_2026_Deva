package org.firstinspires.ftc.teamcode.simple.subsystems;

import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.NECTAR_CLEAR_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.NECTAR_DETECT_MS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.NECTAR_INTERVAL_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.RAMP_FULL_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.WATCHER_SLEEP_MS;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.simple.SimpleHardware;
import org.firstinspires.ftc.teamcode.simple.subsystems.IntakeSubsystem.Intake;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Flap;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Flywheel;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Mode;

/*
 * SENSOR THREAD
 *
 * WHY A THREAD? The OpMode loop can take 20+ ms (drive, telemetry...). A beam can be broken for
 * less time than that, and the loop would miss it. This thread does nothing but read the
 * sensors about every WATCHER_SLEEP_MS (2 ms) and react right away.
 *
 * Every pass it reads b1, b2, b3, limit1, limit2, then runs these rules:
 *
 *   RAMP FULL   b1 + b2 + b3 all broken for RAMP_FULL_S while the intake runs
 *               -> intake + feeder OFF, shooter ON. Happens once, then waits until a beam clears.
 *               Not while shooting or while X (reverse) is held.
 *
 *   MODE        a nectar presses both limit switches -> NECTAR
 *               (while shooting: at once. Otherwise after NECTAR_DETECT_MS, and the flap closes)
 *               both switches released for NECTAR_CLEAR_S -> back to POLLEN
 *
 *   SHOT FEED   while shooting, every nectar that presses both switches makes feeding wait
 *               NECTAR_INTERVAL_S, and the feed motors are stopped here the moment feeding is blocked
 *
 *   POLLEN COUNT (only if countPollen = true - autonomous)
 *               counts pollen on b1. FEEDER_STOP_COUNT -> feeder stops, MAX_POLLEN -> intake +
 *               feeder stop and the flap closes. Not counted while shooting, reversing or at full speed.
 *
 * The OpMode picks the rules before start():
 *   TeleOp 3:  useRampFull = true,  countPollen = false   (the defaults)
 *   Auto:      useRampFull = false, countPollen = true
 */
public class SensorThread {

    // which rules are on (set by the OpMode before start())
    public boolean useRampFull = true;
    public boolean countPollen = false;
    // TeleOp 5 option (the default keeps TeleOp 3 / 4 + the autos exactly as before)
    public boolean useLimitSwitches = true;            // false = limit switches not read, no NECTAR / mode logic

    // live sensor values, for telemetry (volatile = the main loop sees changes right away)
    public volatile boolean b1Broken = false, b2Broken = false, b3Broken = false;
    public volatile boolean limit1Pressed = false, limit2Pressed = false;
    public volatile boolean nectarAtSwitch = false;   // a nectar is sitting on both switches
    public volatile double hz = 0;                    // passes per second

    // ramp full, for telemetry
    public volatile boolean allBroken = false;        // all 3 beams broken right now
    public volatile boolean rampFired = false;        // already acted for this ramp

    private final SimpleHardware robot;
    private final IntakeSubsystem intake;
    private final ShooterSubsystem shooter;

    private Thread thread;
    private volatile boolean running = false;

    private final ElapsedTime allBrokenTimer = new ElapsedTime();    // time since all 3 beams became broken
    private final ElapsedTime bothPressedTimer = new ElapsedTime();  // time both switches have been pressed
    private final ElapsedTime nonePressedTimer = new ElapsedTime();  // time both switches have been released
    private final ElapsedTime hzTimer = new ElapsedTime();
    private boolean bothPressedLastPass = false;
    private int passes = 0;

    public SensorThread(SimpleHardware robot, IntakeSubsystem intake, ShooterSubsystem shooter) {
        this.robot = robot;
        this.intake = intake;
        this.shooter = shooter;
    }

    public void start() {
        if (running) return;
        running = true;
        bothPressedTimer.reset();
        nonePressedTimer.reset();
        hzTimer.reset();
        thread = new Thread(this::run, "SensorThread");
        thread.start();
    }

    public void stop() {
        running = false;
        if (thread == null) return;
        thread.interrupt();
        try {
            thread.join(500);   // wait up to 0.5 s for the thread to finish
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /** Seconds all 3 beams have been broken (0 when they are not). */
    public double allBrokenSeconds() {
        if (!allBroken) return 0;
        return allBrokenTimer.seconds();
    }

    // ==================== THE THREAD ====================

    private void run() {
        while (running && !Thread.currentThread().isInterrupted()) {
            readSensors();
            if (useRampFull) checkRampFull();
            if (countPollen) updatePollenCount();
            if (useLimitSwitches) {
                checkLimitSwitches();
            } else {
                shooter.modeChangeComing = false;   // no switches = never wait for a mode change
            }
            shooter.doWaitingPollenMove();
            countHz();

            if (WATCHER_SLEEP_MS > 0) {
                try {
                    Thread.sleep(WATCHER_SLEEP_MS);
                } catch (InterruptedException e) {
                    return;   // stop() was called
                }
            }
        }
    }

    // read every sensor, all in the same pass
    private void readSensors() {
        b1Broken = robot.isB1Broken();
        b2Broken = robot.isB2Broken();
        b3Broken = robot.isB3Broken();
        if (useLimitSwitches) {
            limit1Pressed = robot.isLimit1Pressed();
            limit2Pressed = robot.isLimit2Pressed();
        } else {
            limit1Pressed = false;
            limit2Pressed = false;
        }
    }

    // ==================== RAMP FULL ====================

    private void checkRampFull() {
        boolean all = b1Broken && b2Broken && b3Broken;

        if (!all) {
            rampFired = false;            // a beam cleared -> ready for the next ramp
        } else if (!allBroken) {
            allBrokenTimer.reset();       // all 3 just became broken -> start timing
        }
        allBroken = all;

        boolean intaking = intake.isRunning() && !intake.isShooting() && !intake.reversing;

        if (all && !rampFired && intaking && allBrokenTimer.seconds() >= RAMP_FULL_S) {
            rampFired = true;
            intake.setIntake(Intake.OFF);
            robot.intake.setPower(0);     // stop right now, don't wait for the main loop
            robot.feeder.setPower(0);
            shooter.setFlywheel(Flywheel.ON);   // spin up, ready for LB
        }
    }

    // ==================== POLLEN COUNT (auto only) ====================

    private void updatePollenCount() {
        PollenCounter pollen = intake.pollen;
        boolean shooting = intake.isShooting();
        boolean reversing = intake.reversing;
        boolean allowed = !shooting && !reversing && intake.intake != Intake.FULL_SPEED;

        boolean wasFull = pollen.isFull();
        boolean wasFeederFull = pollen.isFeederFull();
        pollen.update(b1Broken, allowed);

        // just became full -> stop both motors + close the flap right now
        if (pollen.isFull() && !wasFull) {
            robot.intake.setPower(0);
            robot.feeder.setPower(0);
            shooter.setFlap(Flap.CLOSE);
        }
        // feeder stop time came -> stop the feeder right now (not during a shot or reverse)
        if (pollen.isFeederFull() && !wasFeederFull && !shooting && !reversing) {
            robot.feeder.setPower(0);
        }
    }

    // ==================== LIMIT SWITCHES (mode + shot feed) ====================

    private void checkLimitSwitches() {
        boolean shooting = intake.isShooting();
        boolean both = limit1Pressed && limit2Pressed;
        boolean none = !limit1Pressed && !limit2Pressed;

        // these timers count how long "both" / "none" has been true
        if (!both) bothPressedTimer.reset();
        if (!none) nonePressedTimer.reset();

        // shooting: each nectar that presses both switches makes the feed wait (one at a time)
        if (shooting && both && !bothPressedLastPass) {
            shooter.holdFeed(NECTAR_INTERVAL_S);
        }
        bothPressedLastPass = both;

        if (both && !nectarAtSwitch && (shooting || bothPressedTimer.milliseconds() >= NECTAR_DETECT_MS)) {
            // a nectar arrived -> NECTAR
            nectarAtSwitch = true;
            shooter.setMode(Mode.NECTAR, true);
            if (!shooting) {
                shooter.setFlap(Flap.CLOSE);   // don't close the flap during an LB shot
            }
        } else if (none && nectarAtSwitch && nonePressedTimer.seconds() >= NECTAR_CLEAR_S) {
            // the nectar was shot -> POLLEN
            nectarAtSwitch = false;
            shooter.setMode(Mode.POLLEN, true);
        }

        // a mode change is about to happen -> the shot feed waits (see shooter.feedReady())
        shooter.modeChangeComing = (both && !nectarAtSwitch) || (none && nectarAtSwitch);

        // feeding must not run right now -> stop the motors here, don't wait for the main loop
        if (shooting && !intake.reversing && intake.feedBlocked()) {
            robot.intake.setPower(0);
            robot.feeder.setPower(0);
        }
    }

    private void countHz() {
        passes++;
        if (hzTimer.seconds() >= 1) {
            hz = passes / hzTimer.seconds();
            passes = 0;
            hzTimer.reset();
        }
    }
}
