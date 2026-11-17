package org.firstinspires.ftc.teamcode.simple.subsystems;

import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.FEEDER_STOP_COUNT;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.FEEDER_STOP_DELAY_MS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.MAX_POLLEN;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.MIN_BREAK_MS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.MIN_CLEAR_MS;

import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * POLLEN COUNTER - counts pollen passing beam b1. Only turned on in autonomous
 * (SensorThread.countPollen = true). In TeleOp nobody updates it, so the count stays 0.
 *
 * One pollen = the beam is broken for at least MIN_BREAK_MS, after being clear for at least
 * MIN_CLEAR_MS. (This ignores quick flickers of the beam.)
 *
 *   count reaches FEEDER_STOP_COUNT  -> feederFull = true, FEEDER_STOP_DELAY_MS later
 *   count reaches MAX_POLLEN         -> full = true right away
 *
 * The IntakeSubsystem reads isFull() / isFeederFull() to stop its motors.
 * update() is called by the sensor thread, reset() by commands on the main thread,
 * so both are "synchronized" (only one thread inside at a time).
 */
public class PollenCounter {

    private volatile int count = 0;
    private volatile boolean feederFull = false;
    private volatile boolean full = false;

    private boolean feederStopWaiting = false;          // feeder stop is counting down
    private final ElapsedTime feederStopTimer = new ElapsedTime();

    // beam timing
    private boolean beamBrokenLastTime = false;
    private boolean pollenInBeam = false;               // this pollen was already counted
    private final ElapsedTime brokenTimer = new ElapsedTime();   // time since the beam became broken
    private final ElapsedTime clearTimer = new ElapsedTime();    // time since the beam became clear

    /**
     * @param broken          beam b1 is broken right now
     * @param countingAllowed false = a pollen in the beam is not counted (shooting, reversing...)
     */
    public synchronized void update(boolean broken, boolean countingAllowed) {
        if (broken && !beamBrokenLastTime) brokenTimer.reset();
        if (!broken && beamBrokenLastTime) clearTimer.reset();
        double brokenMs = brokenTimer.milliseconds();
        double clearMs = clearTimer.milliseconds();

        // a new pollen in the beam
        if (broken && !pollenInBeam && brokenMs >= MIN_BREAK_MS && clearMs >= MIN_CLEAR_MS) {
            pollenInBeam = true;
            if (countingAllowed) {
                count = count + 1;
                if (count >= FEEDER_STOP_COUNT && !feederFull && !feederStopWaiting) {
                    feederStopWaiting = true;      // stop the feeder a bit later
                    feederStopTimer.reset();
                }
                if (count >= MAX_POLLEN) {
                    full = true;
                }
            }
        }
        // the beam has been clear long enough -> ready for the next pollen
        if (!broken && clearMs >= MIN_CLEAR_MS) {
            pollenInBeam = false;
        }
        beamBrokenLastTime = broken;

        // the delayed feeder stop
        if (feederStopWaiting && feederStopTimer.milliseconds() >= FEEDER_STOP_DELAY_MS) {
            feederStopWaiting = false;
            feederFull = true;
        }
    }

    /** Count back to 0. */
    public synchronized void reset() {
        count = 0;
        feederStopWaiting = false;
        feederFull = false;
        full = false;
    }

    public int getCount() {
        return count;
    }

    public boolean isFull() {
        return full;
    }

    public boolean isFeederFull() {
        return feederFull;
    }
}
