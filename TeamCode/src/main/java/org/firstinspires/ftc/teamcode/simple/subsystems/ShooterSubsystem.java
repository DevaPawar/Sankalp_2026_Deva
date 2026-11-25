package org.firstinspires.ftc.teamcode.simple.subsystems;

import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.ADJUST_MOVE_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.ADJUST_NECTAR_POS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.ADJUST_POLLEN_POS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.AUTO_NECTAR_VELOCITY;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.AUTO_POLLEN_VELOCITY;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.HOOD_NECTAR_POS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.HOOD_POLLEN_POS;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.NECTAR2_kF;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.NECTAR2_kP;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.NECTAR_kD;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.NECTAR_kF;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.NECTAR_kI;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.NECTAR_kP;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.NOMINAL_VOLTAGE;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.POLLEN2_kF;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.POLLEN2_kP;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.POLLEN_ADJUST_DELAY_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.POLLEN_kD;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.POLLEN_kF;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.POLLEN_kI;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.POLLEN_kP;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOTER_I_MAX;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOTER_READY_TOL;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOTER_VOLTAGE_COMP;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.TELE_NECTAR_VELOCITY;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.TELE_POLLEN_VELOCITY;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.flapClose;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.flapOpen;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.servo2Close;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.servo2Open;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.simple.SimpleHardware;

/*
 * SHOOTER SUBSYSTEM
 *
 * Owns: the 2 flywheel motors, the hood + adjust servos (set by the mode), the flap, servo2.
 *
 *   Flywheel  OFF / ON          ON = a PIDF holds each motor at the mode's speed
 *   Mode      POLLEN / NECTAR   picks the speed, the PIDF gains and the hood + adjust positions
 *   Flap      OPEN / CLOSE
 *   Servo2    OPEN / CLOSE
 *
 * The set...() methods only change a state. periodic() (called once every loop) reads the
 * motors and sends the power.
 *
 * FEED HOLD: when the hood / adjust servos move, the shot feeding must wait for them.
 * The intake asks feedReady() before it feeds.
 *
 * "synchronized" = only one thread at a time can run these methods. The sensor thread
 * also calls them, so this stops the two threads from changing things at the same moment.
 * "volatile" = a value one thread changes is seen right away by the other thread.
 */
public class ShooterSubsystem {

    public enum Flywheel { OFF, ON }
    public enum Mode { POLLEN, NECTAR }
    public enum Flap { OPEN, CLOSE }
    public enum Servo2 { OPEN, CLOSE }

    public volatile Flywheel flywheel = Flywheel.OFF;
    public volatile Mode mode = Mode.POLLEN;
    public volatile Flap flap = null;      // null = never sent yet
    public Servo2 servo2 = null;

    // false = TeleOp speeds (TELE_*_VELOCITY), true = autonomous speeds (AUTO_*_VELOCITY).
    // The auto sets this to true right after making the subsystem.
    public boolean isAuto = false;

    // numbers for telemetry
    public double target = 0, velocity = 0, v1 = 0, v2 = 0, power1 = 0, power2 = 0, voltage = 12;

    private final SimpleHardware robot;
    private final VelocityPIDF pidf1 = new VelocityPIDF();   // shooter1, uses its own encoder
    private final VelocityPIDF pidf2 = new VelocityPIDF();   // shooter2, uses its own encoder
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private Mode lastPidfMode = Mode.POLLEN;

    // feed hold timing (seconds, from now())
    private volatile boolean pollenMoveWaiting = false;   // a delayed move back to POLLEN is waiting
    private volatile double pollenMoveTime = 0;           // ...and happens at this time
    private volatile double feedHoldUntil = 0;            // no shot feeding before this time
    public volatile boolean modeChangeComing = false;     // set by the sensor thread

    public ShooterSubsystem(SimpleHardware robot) {
        this.robot = robot;
        robot.setShooterPower(0);
        voltage = robot.voltageSensor.getVoltage();
    }

    /** Current time in seconds. */
    private static double now() {
        return System.nanoTime() / 1e9;
    }

    // ==================== FLYWHEEL ====================

    public synchronized void setFlywheel(Flywheel newState) {
        if (flywheel != newState) {
            resetPidf();               // start the PIDF fresh every time it turns on / off
        }
        flywheel = newState;
        if (newState == Flywheel.OFF) {
            power1 = 0;
            power2 = 0;
            robot.setShooterPower(0);
        }
    }

    public void toggleFlywheel() {
        if (isOn()) {
            setFlywheel(Flywheel.OFF);
        } else {
            setFlywheel(Flywheel.ON);
        }
    }

    public boolean isOn() {
        return flywheel == Flywheel.ON;
    }

    public boolean atSpeed() {
        return isOn() && Math.abs(target - velocity) <= SHOOTER_READY_TOL;
    }

    // ==================== MODE ====================

    /**
     * Change POLLEN / NECTAR.
     * To NECTAR (or moveNow = true): the hood + adjust servos move right away.
     * Back to POLLEN: they move POLLEN_ADJUST_DELAY_S later (lets the last nectar leave first).
     */
    public synchronized void setMode(Mode newMode, boolean moveNow) {
        if (mode == newMode) return;
        mode = newMode;
        if (newMode == Mode.NECTAR || moveNow) {
            pollenMoveWaiting = false;          // cancel a waiting move back to POLLEN
            moveServosFor(newMode);
        } else {
            pollenMoveWaiting = true;
            pollenMoveTime = now() + POLLEN_ADJUST_DELAY_S;
        }
    }

    public void toggleMode() {
        if (mode == Mode.POLLEN) {
            setMode(Mode.NECTAR, false);
        } else {
            setMode(Mode.POLLEN, false);
        }
    }

    /** Set the mode AND move the servos now, even if the mode is the same (used at start). */
    public synchronized void forceMode(Mode newMode) {
        mode = newMode;
        pollenMoveWaiting = false;
        moveServosFor(newMode);
    }

    /** Does the waiting move back to POLLEN once its time comes. */
    public synchronized void doWaitingPollenMove() {
        if (pollenMoveWaiting && now() >= pollenMoveTime) {
            pollenMoveWaiting = false;
            moveServosFor(Mode.POLLEN);
        }
    }

    private void moveServosFor(Mode m) {
        if (m == Mode.NECTAR) {
            robot.setAdjust(ADJUST_NECTAR_POS);
            robot.setHood(HOOD_NECTAR_POS);
        } else {
            robot.setAdjust(ADJUST_POLLEN_POS);
            robot.setHood(HOOD_POLLEN_POS);
        }
        holdFeed(ADJUST_MOVE_S);   // servos are moving -> feeding waits
    }

    // ==================== FLAP + SERVO2 ====================

    public synchronized void setFlap(Flap newState) {
        if (flap == newState) return;   // only send when it changes (each servo write takes time)
        flap = newState;
        if (newState == Flap.OPEN) {
            robot.flap.setPosition(flapOpen);
        } else {
            robot.flap.setPosition(flapClose);
        }
    }

    public void setServo2(Servo2 newState) {
        servo2 = newState;
        if (newState == Servo2.OPEN) {
            robot.servo2.setPosition(servo2Open);
        } else {
            robot.servo2.setPosition(servo2Close);
        }
    }

    // ==================== FEED HOLD ====================

    /** Shot feeding waits at least this many seconds from now. */
    public synchronized void holdFeed(double seconds) {
        feedHoldUntil = Math.max(feedHoldUntil, now() + seconds);
    }

    /** True when the shot is allowed to feed: no mode change coming, no servo move waiting, no hold. */
    public boolean feedReady() {
        return !modeChangeComing && !pollenMoveWaiting && now() >= feedHoldUntil;
    }

    // ==================== EVERY LOOP ====================

    public void periodic() {
        doWaitingPollenMove();
        keepServosAtModePosition();

        // read the speeds
        v1 = robot.getShooter1Velocity();
        v2 = -robot.getShooter2Velocity();
        velocity = (v1 + v2) / 2;

        // battery voltage is a slow read, so only every 100 ms
        if (voltageTimer.milliseconds() >= 100) {
            voltageTimer.reset();
            voltage = robot.voltageSensor.getVoltage();
        }

        // new mode = new target + gains -> start the PIDF fresh
        Mode currentMode = mode;
        if (currentMode != lastPidfMode) {
            resetPidf();
        }
        lastPidfMode = currentMode;

        if (flywheel == Flywheel.ON) {
            runPidf(currentMode);
        } else {
            target = 0;
            power1 = 0;
            power2 = 0;
        }
        robot.shooter1.setPower(power1);
        robot.shooter2.setPower(power2);
    }

    // sends the hood + adjust positions every loop, so Dashboard changes show up right away
    private synchronized void keepServosAtModePosition() {
        if (pollenMoveWaiting) return;   // the delayed move to POLLEN hasn't happened yet
        if (mode == Mode.NECTAR) {
            robot.setHood(HOOD_NECTAR_POS);
            robot.setAdjust(ADJUST_NECTAR_POS);
        } else {
            robot.setHood(HOOD_POLLEN_POS);
            robot.setAdjust(ADJUST_POLLEN_POS);
        }
    }

    private void runPidf(Mode m) {
        double out1;
        double out2;
        target = targetVelocity(m);
        if (m == Mode.NECTAR) {
            out1 = pidf1.update(target, v1, NECTAR_kP, NECTAR_kI, NECTAR_kD, NECTAR_kF, SHOOTER_I_MAX);
            out2 = pidf2.update(target, v2, NECTAR2_kP, NECTAR_kI, NECTAR_kD, NECTAR2_kF, SHOOTER_I_MAX);
        } else {
            out1 = pidf1.update(target, v1, POLLEN_kP, POLLEN_kI, POLLEN_kD, POLLEN_kF, SHOOTER_I_MAX);
            out2 = pidf2.update(target, v2, POLLEN2_kP, POLLEN_kI, POLLEN_kD, POLLEN2_kF, SHOOTER_I_MAX);
        }

        // battery high -> a little less power, battery low -> a little more
        double voltageScale = 1;
        if (SHOOTER_VOLTAGE_COMP && voltage > 1) {
            voltageScale = NOMINAL_VOLTAGE / voltage;
        }

        // 0 to 1 only: never spin the flywheel backwards
        power1 = Range.clip(out1 * voltageScale, 0, 1);
        power2 = Range.clip(out2 * voltageScale, 0, 1);
    }

    /** The speed for this mode: TeleOp speeds, or AUTO_ speeds when isAuto is true. */
    private double targetVelocity(Mode m) {
        if (isAuto) {
            if (m == Mode.NECTAR) return AUTO_NECTAR_VELOCITY;
            return AUTO_POLLEN_VELOCITY;
        }
        if (m == Mode.NECTAR) return TELE_NECTAR_VELOCITY;
        return TELE_POLLEN_VELOCITY;
    }

    private void resetPidf() {
        pidf1.reset();
        pidf2.reset();
    }

    public VelocityPIDF pidf1() {
        return pidf1;
    }

    public VelocityPIDF pidf2() {
        return pidf2;
    }

    public void stop() {
        flywheel = Flywheel.OFF;
        resetPidf();
        power1 = 0;
        power2 = 0;
        robot.setShooterPower(0);
    }
}
