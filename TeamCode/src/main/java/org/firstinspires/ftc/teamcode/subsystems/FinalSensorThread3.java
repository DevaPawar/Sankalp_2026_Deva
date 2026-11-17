package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.hdware.final_Globals.NECTAR_CLEAR_S;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.NECTAR_DETECT_MS;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.NECTAR_INTERVAL_S;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.RAMP_FULL_S;
import static org.firstinspires.ftc.teamcode.hdware.final_Globals.WATCHER_SLEEP_MS;

import org.firstinspires.ftc.teamcode.hdware.FinalHardware;
import org.firstinspires.ftc.teamcode.subsystems.FinalIntake2Subsystem.INTAKE;
import org.firstinspires.ftc.teamcode.subsystems.FinalShooter2Subsystem.FLAP;
import org.firstinspires.ftc.teamcode.subsystems.FinalShooter2Subsystem.MODE;
import org.firstinspires.ftc.teamcode.subsystems.FinalShooter2Subsystem.SHOOTER;

/*
 * ============================== SENSOR THREAD 3 ==============================
 *
 * For FinalCommandTeleOp3. Own thread: reads all 3 beam breaks (b1, b2, b3) and both limit
 * switches every WATCHER_SLEEP_MS, so they react right away instead of once per OpMode loop.
 * Same as FinalSensorThread2 but NO pollen count, plus b3 and the ramp-full rule:
 *
 *   RAMP FULL (b1 + b2 + b3) - all 3 broken for RAMP_FULL_S while the intake runs
 *                              -> intake + feeder OFF, shooter ON. Fires once, re-arms when
 *                              any beam clears. Not while shooting or reversing (X).
 *   MODE (limit 1 + 2)       - nectar arrives (both pressed) -> NECTAR
 *                              (shooting: at once, otherwise after NECTAR_DETECT_MS + flap CLOSED)
 *                              nectar leaves (both released NECTAR_CLEAR_S) -> POLLEN
 *   SHOT FEED                - every nectar on both switches holds the feed NECTAR_INTERVAL_S,
 *                              and the feed is cut here the moment it is blocked
 */
public class FinalSensorThread3 {

    private final FinalHardware robot;
    private final FinalIntake2Subsystem intake;
    private final FinalShooter2Subsystem shooter;

    private Thread thread;
    private volatile boolean running = false;

    // live readouts for telemetry
    public volatile boolean b1Broken = false, b2Broken = false, b3Broken = false;
    public volatile boolean limit1Pressed = false, limit2Pressed = false;
    public volatile boolean nectarAtSwitch = false;   // debounced: a nectar is on both limit switches
    public volatile double hz = 0;

    // ramp full readouts
    public volatile boolean allBroken = false;        // b1 + b2 + b3 broken right now
    public volatile boolean rampFired = false;        // already acted for this "all broken" period
    private volatile long allBrokenSinceNs = 0;

    public FinalSensorThread3(FinalHardware robot, FinalIntake2Subsystem intake, FinalShooter2Subsystem shooter) {
        this.robot = robot;
        this.intake = intake;
        this.shooter = shooter;
    }

    public void start() {
        if (running) return;
        running = true;
        thread = new Thread(this::watch, "FinalSensorThread3");
        thread.start();
    }

    public void stop() {
        running = false;
        if (thread == null) return;
        thread.interrupt();
        try {
            thread.join(500);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /** Seconds all 3 beams have been broken (0 when not). */
    public double allBrokenSeconds() {
        return allBroken ? (System.nanoTime() - allBrokenSinceNs) / 1e9 : 0;
    }

    private void watch() {
        long bothSinceNs = System.nanoTime();   // last time NOT both pressed
        long noneSinceNs = System.nanoTime();   // last time something was pressed
        boolean bothPrev = false;

        long windowStart = System.nanoTime();
        int polls = 0;

        while (running && !Thread.currentThread().isInterrupted()) {
            //TODO read every sensor first, all in the same poll
            boolean beam1 = robot.isB1Broken();
            boolean beam2 = robot.isB2Broken();
            boolean beam3 = robot.isB3Broken();
            boolean l1 = robot.isLimit1Pressed();
            boolean l2 = robot.isLimit2Pressed();
            long now = System.nanoTime();

            b1Broken = beam1;
            b2Broken = beam2;
            b3Broken = beam3;
            limit1Pressed = l1;
            limit2Pressed = l2;

            boolean shooting = intake.isShooting();
            boolean reversing = intake.reversing;

            //TODO ramp full - all 3 beams broken long enough -> intake + feeder off, shooter on
            boolean all = beam1 && beam2 && beam3;
            if (!all) {
                rampFired = false;                  // a beam cleared -> re-arm
            } else if (!allBroken) {
                allBrokenSinceNs = now;             // just became all broken -> start timing
            }
            allBroken = all;
            boolean intaking = intake.isRunning() && !shooting && !reversing;
            if (all && !rampFired && intaking && (now - allBrokenSinceNs) / 1e9 >= RAMP_FULL_S) {
                rampFired = true;
                intake.updateState(INTAKE.OFF);
                robot.intake.setPower(0);           // stop right now, don't wait for the main loop
                robot.feeder.setPower(0);
                shooter.updateState(SHOOTER.ON);    // spin up, ready for LB
            }

            //TODO limit switches - mode follows the piece on them
            boolean both = l1 && l2;
            boolean none = !l1 && !l2;
            if (!both) bothSinceNs = now;
            if (!none) noneSinceNs = now;
            double bothMs = (now - bothSinceNs) / 1e6;
            double noneMs = (now - noneSinceNs) / 1e6;

            // shooting: every nectar that presses both switches waits NECTAR_INTERVAL_S (one at a time)
            if (shooting && both && !bothPrev) shooter.holdFeed(NECTAR_INTERVAL_S);
            bothPrev = both;

            if (both && !nectarAtSwitch && (shooting || bothMs >= NECTAR_DETECT_MS)) {
                nectarAtSwitch = true;                       // nectar arrived -> NECTAR
                shooter.setMode(MODE.NECTAR, true);
                if (!shooting) shooter.updateState(FLAP.CLOSE);   // don't cut off an LB shot
            } else if (none && nectarAtSwitch && noneMs >= NECTAR_CLEAR_S * 1000) {
                nectarAtSwitch = false;                      // nectar was shot -> POLLEN
                shooter.setMode(MODE.POLLEN, true);
            }
            // a mode change is coming -> shot feed pauses (adjustReady)
            shooter.switchChanging = (both && !nectarAtSwitch) || (none && nectarAtSwitch);

            // feed must not run right now -> stop it here, don't wait for the main loop
            if (shooting && !reversing && intake.feedBlocked()) {
                robot.intake.setPower(0);
                robot.feeder.setPower(0);
            }

            //TODO delayed NECTAR -> POLLEN adjust servo move
            shooter.applyPendingPollenAdjust(now);

            polls++;
            if (now - windowStart >= 1_000_000_000L) {
                hz = polls * 1e9 / (now - windowStart);
                polls = 0;
                windowStart = now;
            }

            if (WATCHER_SLEEP_MS > 0) {
                try {Thread.sleep(WATCHER_SLEEP_MS);
                } catch (InterruptedException e) {
                    return;
                }
            }
        }
    }
}
