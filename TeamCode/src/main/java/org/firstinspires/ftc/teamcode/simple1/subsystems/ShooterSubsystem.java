package org.firstinspires.ftc.teamcode.simple1.subsystems;

import static org.firstinspires.ftc.teamcode.simple1.Globals.*;

import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.simple1.hardware.RobotHardware;

/*
 * Flywheel (2 motors, own PIDF each, same as simple/), flap, servo2, hood + adjust, turret.
 * Servos only move when a command / updateState() sets them - never in periodic().
 * periodic() runs the flywheel PIDF every loop.
 */
public class ShooterSubsystem extends SubsystemBase {

    public enum SHOOTER { OFF, ON }
    public enum FLAP { OPEN, CLOSE }
    public enum SERVO2 { OPEN, CLOSE }
    public enum HOOD { POLLEN }
    public enum TURRET { TELE }

    public SHOOTER shooter = SHOOTER.OFF;
    public FLAP flap = null;       // null = never sent
    public SERVO2 servo2 = null;

    // telemetry
    public double target = 0, velocity = 0, v1 = 0, v2 = 0, power1 = 0, power2 = 0, voltage = 12;

    private final RobotHardware robot;
    private final Pidf pidf1 = new Pidf(), pidf2 = new Pidf();
    private final ElapsedTime voltageTimer = new ElapsedTime();

    public ShooterSubsystem(RobotHardware robot) {
        this.robot = robot;
        voltage = robot.voltageSensor.getVoltage();
    }

    // ==================== STATES ====================

    public void updateState(SHOOTER state) {
        if (state != shooter) {
            pidf1.reset();
            pidf2.reset();
        }
        shooter = state;
    }

    public void updateState(FLAP state) {
        flap = state;
        robot.flap.setPosition(state == FLAP.OPEN ? FLAP_OPEN : FLAP_CLOSE);
    }

    public void updateState(SERVO2 state) {
        servo2 = state;
        robot.servo2.setPosition(state == SERVO2.OPEN ? SERVO2_OPEN : SERVO2_CLOSE);
    }

    public void updateState(HOOD state) {
        robot.setHood(HOOD_POS);
        robot.adjust.setPosition(Range.clip(ADJUST_POS, 0, 1));
    }

    public void updateState(TURRET state) {
        robot.setTurret(TURRET_POS);
    }

    public InstantCommand SHOOTERCommand(SHOOTER state) { return new InstantCommand(() -> updateState(state)); }
    public InstantCommand FLAPCommand(FLAP state)       { return new InstantCommand(() -> updateState(state)); }
    public InstantCommand SERVO2Command(SERVO2 state)   { return new InstantCommand(() -> updateState(state)); }
    public InstantCommand HOODCommand(HOOD state)       { return new InstantCommand(() -> updateState(state)); }
    public InstantCommand TURRETCommand(TURRET state)   { return new InstantCommand(() -> updateState(state)); }

    public boolean isOn() {
        return shooter == SHOOTER.ON;
    }

    /** On and within buffer ticks/s of the target. */
    public boolean isReadyToShoot(double buffer) {
        return isOn() && Math.abs(target - velocity) <= buffer;
    }

    public boolean isReadyToShoot() {
        return isReadyToShoot(SHOOTER_READY_TOL);
    }

    // ==================== EVERY LOOP ====================

    @Override
    public void periodic() {
        v1 = robot.getShooter1Velocity();
        v2 = robot.getShooter2Velocity();
        velocity = (v1 + v2) / 2;

        if (voltageTimer.milliseconds() >= 100) {   // slow read
            voltageTimer.reset();
            voltage = robot.voltageSensor.getVoltage();
        }

        if (shooter == SHOOTER.ON) {
            target = SHOOTER_VELOCITY;
            double scale = (SHOOTER_VOLTAGE_COMP && voltage > 1) ? NOMINAL_VOLTAGE / voltage : 1;
            power1 = Range.clip(pidf1.update(target, v1, SHOOTER1_kP, SHOOTER1_kI, SHOOTER1_kD, SHOOTER1_kF) * scale, 0, 1);
            power2 = Range.clip(pidf2.update(target, v2, SHOOTER2_kP, SHOOTER2_kI, SHOOTER2_kD, SHOOTER2_kF) * scale, 0, 1);
        } else {
            target = 0;
            power1 = 0;
            power2 = 0;
        }
        robot.shooter1.setPower(power1);
        robot.shooter2.setPower(power2);
    }

    public void stop() {
        updateState(SHOOTER.OFF);
        power1 = 0;
        power2 = 0;
        robot.shooter1.setPower(0);
        robot.shooter2.setPower(0);
    }

    /** power = kP*e + kI*sum(e dt) + kD*de/dt + kF*target   (same as simple/VelocityPIDF). */
    private static class Pidf {
        private final ElapsedTime timer = new ElapsedTime();
        private double sum = 0, lastError = 0;
        private boolean first = true;

        void reset() {
            sum = 0;
            lastError = 0;
            first = true;
        }

        double update(double target, double measured, double kP, double kI, double kD, double kF) {
            double dt = timer.seconds();
            timer.reset();
            double error = target - measured;
            if (first) {
                dt = 0;
                lastError = error;
                first = false;
            }
            if (dt > 0) sum += error * dt;
            if (kI != 0) {
                double limit = SHOOTER_I_MAX / Math.abs(kI);
                sum = Range.clip(sum, -limit, limit);
            }
            double d = dt > 0 ? (error - lastError) / dt : 0;
            lastError = error;
            return kP * error + kI * sum + kD * d + kF * target;
        }
    }
}
