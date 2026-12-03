package org.firstinspires.ftc.teamcode.simple1.subsystems;

import static org.firstinspires.ftc.teamcode.simple1.Globals.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.simple1.hardware.RobotHardware;

/*
 * SHOOTER SUBSYSTEM 7 - same as ShooterSubsystem (flap, servo2, hood, commands, isReadyToShoot),
 * but the flywheel uses the HUB's built-in velocity PIDF:
 *     shooterN.setVelocityPIDFCoefficients(SHOOTER7_N_kP, kI, kD, kF) + shooterN.setVelocity(SHOOTER7_N_VELOCITY)
 *     (N = 1 or 2: the two motors drive DIFFERENT flywheels, each has its own target + PIDF)
 *
 * Per motor (Globals SHOOTER7_1_HUB_PID / SHOOTER7_2_HUB_PID):
 *   true   HUB PID   RUN_USING_ENCODER, the hub runs the PIDF at 20 Hz+ by itself
 *   false  SOFTWARE  RUN_WITHOUT_ENCODER, our PIDF (SHOOTER1_k* / SHOOTER2_k*) like TeleOp 6
 *
 * SAFETY: the hub PID only works when the motor's encoder counts the same way as the motor turns.
 * If a hub-PID motor reads BACKWARDS (< -SHOOTER7_RUNAWAY_TPS) for SHOOTER7_RUNAWAY_S while ON,
 * it is switched to SOFTWARE for the rest of the OpMode (runawayN = true, shown on telemetry).
 *
 * Turret: TURRET7_POS (TeleOp 7 sends it once).
 */
public class ShooterSubsystem7 extends ShooterSubsystem {

    private final RobotHardware robot;

    // what each motor is doing right now
    public boolean hub1 = false, hub2 = false;           // true = hub PID is running that motor
    public boolean runaway1 = false, runaway2 = false;   // safety tripped -> software from now on
    public double raw1 = 0, raw2 = 0;                    // raw getVelocity() (motor direction applied)

    public double target1 = 0, target2 = 0;              // each flywheel has its own target (ticks/s)

    private boolean modeSet1 = false, modeSet2 = false;
    private double sent1P = Double.NaN, sent1I, sent1D, sent1F;   // last coefficients sent to each hub motor
    private double sent2P = Double.NaN, sent2I, sent2D, sent2F;
    private final ElapsedTime backwards1 = new ElapsedTime(), backwards2 = new ElapsedTime();
    private final SoftPidf soft1 = new SoftPidf(), soft2 = new SoftPidf();
    private final ElapsedTime voltageTimer7 = new ElapsedTime();

    public ShooterSubsystem7(RobotHardware robot) {
        super(robot);
        this.robot = robot;
    }

    // ==================== STATES ====================

    @Override
    public void updateState(SHOOTER state) {
        if (state != shooter) {
            soft1.reset();
            soft2.reset();
            backwards1.reset();
            backwards2.reset();
        }
        super.updateState(state);
    }

    @Override
    public void updateState(TURRET state) {
        robot.setTurret(TURRET7_POS);
    }

    // ==================== EVERY LOOP ====================

    @Override
    public void periodic() {
        setupModes();

        raw1 = robot.shooter1.getVelocity();
        raw2 = robot.shooter2.getVelocity();
        v1 = hub1 ? raw1 : robot.getShooter1Velocity();
        v2 = hub2 ? raw2 : robot.getShooter2Velocity();
        velocity = (v1 + v2) / 2;

        if (voltageTimer7.milliseconds() >= 100) {
            voltageTimer7.reset();
            voltage = robot.voltageSensor.getVoltage();
        }

        boolean on = shooter == SHOOTER.ON;
        target1 = on ? SHOOTER7_1_VELOCITY : 0;
        target2 = on ? SHOOTER7_2_VELOCITY : 0;
        target = (target1 + target2) / 2;

        // ---------- safety: a hub-PID motor that reads backwards is running away ----------
        if (on && hub1) {
            if (raw1 > -SHOOTER7_RUNAWAY_TPS) backwards1.reset();
            else if (backwards1.seconds() >= SHOOTER7_RUNAWAY_S) runaway1 = true;
        }
        if (on && hub2) {
            if (raw2 > -SHOOTER7_RUNAWAY_TPS) backwards2.reset();
            else if (backwards2.seconds() >= SHOOTER7_RUNAWAY_S) runaway2 = true;
        }
        if (runaway1 || runaway2) setupModes();   // switch the tripped motor right now

        double scale = (SHOOTER_VOLTAGE_COMP && voltage > 1) ? NOMINAL_VOLTAGE / voltage : 1;

        // ---------- shooter1 ----------
        if (hub1) {
            robot.shooter1.setVelocity(target1);  // 0 = stop
            power1 = Double.NaN;                  // the hub decides the power
        } else {
            power1 = on ? Range.clip(soft1.update(target1, v1, SHOOTER1_kP, SHOOTER1_kI, SHOOTER1_kD, SHOOTER1_kF) * scale, 0, 1) : 0;
            robot.shooter1.setPower(power1);
        }

        // ---------- shooter2 ----------
        if (hub2) {
            robot.shooter2.setVelocity(target2);
            power2 = Double.NaN;
        } else {
            power2 = on ? Range.clip(soft2.update(target2, v2, SHOOTER2_kP, SHOOTER2_kI, SHOOTER2_kD, SHOOTER2_kF) * scale, 0, 1) : 0;
            robot.shooter2.setPower(power2);
        }
    }

    /** Puts each motor in the right run mode, and sends the hub PIDF numbers when they change on the Dashboard. */
    private void setupModes() {
        boolean want1 = SHOOTER7_1_HUB_PID && !runaway1;
        boolean want2 = SHOOTER7_2_HUB_PID && !runaway2;

        if (!modeSet1 || want1 != hub1) {
            setMode(robot.shooter1, want1);
            hub1 = want1;
            modeSet1 = true;
            soft1.reset();
            sent1P = Double.NaN;   // re-send the coefficients
        }
        if (!modeSet2 || want2 != hub2) {
            setMode(robot.shooter2, want2);
            hub2 = want2;
            modeSet2 = true;
            soft2.reset();
            sent2P = Double.NaN;
        }

        // hub coefficients: a hub command each, so only when a number changed (each motor its own)
        if (hub1 && (SHOOTER7_1_kP != sent1P || SHOOTER7_1_kI != sent1I || SHOOTER7_1_kD != sent1D || SHOOTER7_1_kF != sent1F)) {
            robot.shooter1.setVelocityPIDFCoefficients(SHOOTER7_1_kP, SHOOTER7_1_kI, SHOOTER7_1_kD, SHOOTER7_1_kF);
            sent1P = SHOOTER7_1_kP;
            sent1I = SHOOTER7_1_kI;
            sent1D = SHOOTER7_1_kD;
            sent1F = SHOOTER7_1_kF;
        }
        if (hub2 && (SHOOTER7_2_kP != sent2P || SHOOTER7_2_kI != sent2I || SHOOTER7_2_kD != sent2D || SHOOTER7_2_kF != sent2F)) {
            robot.shooter2.setVelocityPIDFCoefficients(SHOOTER7_2_kP, SHOOTER7_2_kI, SHOOTER7_2_kD, SHOOTER7_2_kF);
            sent2P = SHOOTER7_2_kP;
            sent2I = SHOOTER7_2_kI;
            sent2D = SHOOTER7_2_kD;
            sent2F = SHOOTER7_2_kF;
        }
    }

    /** Ready = ON and EACH flywheel within buffer ticks/s of its own target. */
    @Override
    public boolean isReadyToShoot(double buffer) {
        return isOn() && Math.abs(target1 - v1) <= buffer && Math.abs(target2 - v2) <= buffer;
    }

    private static void setMode(DcMotorEx m, boolean hubPid) {
        m.setPower(0);
        m.setMode(hubPid ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public String modeText1() { return runaway1 ? "SOFTWARE (runaway tripped!)" : hub1 ? "HUB PID" : "SOFTWARE"; }
    public String modeText2() { return runaway2 ? "SOFTWARE (runaway tripped!)" : hub2 ? "HUB PID" : "SOFTWARE"; }

    /** Same software PIDF as ShooterSubsystem (used for a motor that is not on the hub PID). */
    private static class SoftPidf {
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
