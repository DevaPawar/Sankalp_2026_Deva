package org.firstinspires.ftc.teamcode.simple.subsystems;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/*
 * Speed controller for ONE flywheel motor.
 *
 *   error = target speed - measured speed
 *   power = kP * error                    (push harder when we are far from the target)
 *         + kI * error added up over time (fixes a small error that never goes away)
 *         + kD * how fast the error changes
 *         + kF * target                   (the power the target speed "normally" needs)
 *
 * The gains are passed in every time, so changes on FTC Dashboard work right away.
 * Call reset() when the shooter turns on/off or the gains change.
 */
public class VelocityPIDF {

    private final ElapsedTime timer = new ElapsedTime();
    private double errorSum = 0;      // the "I" part: error added up over time
    private double lastError = 0;
    private boolean firstUpdate = true;

    // the last value of each part, for telemetry
    public double pTerm = 0, iTerm = 0, dTerm = 0, fTerm = 0, error = 0;

    public void reset() {
        errorSum = 0;
        lastError = 0;
        firstUpdate = true;
        pTerm = 0;
        iTerm = 0;
        dTerm = 0;
        fTerm = 0;
        error = 0;
    }

    public double update(double target, double measured,
                         double kP, double kI, double kD, double kF, double iMax) {
        double dt = timer.seconds();   // time since the last update
        timer.reset();

        error = target - measured;

        // the first update has no "last time", so skip I and D once
        if (firstUpdate) {
            dt = 0;
            lastError = error;
            firstUpdate = false;
        }

        if (dt > 0) {
            errorSum = errorSum + error * dt;
        }
        // limit the I part so kI * errorSum is never bigger than iMax
        if (kI != 0) {
            double limit = iMax / Math.abs(kI);
            errorSum = Range.clip(errorSum, -limit, limit);
        }

        double errorChange = 0;
        if (dt > 0) {
            errorChange = (error - lastError) / dt;
        }
        lastError = error;

        pTerm = kP * error;
        iTerm = kI * errorSum;
        dTerm = kD * errorChange;
        fTerm = kF * target;
        return pTerm + iTerm + dTerm + fTerm;
    }
}
