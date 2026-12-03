package org.firstinspires.ftc.teamcode.simple1.subsystems;

import static org.firstinspires.ftc.teamcode.simple1.Globals.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.simple1.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.simple1.hardware.VelocityFFController;

/*
 * SHOOTER SUBSYSTEM 8 - same as ShooterSubsystem (flap, servo2, hood, commands), but each
 * flywheel runs its own VelocityFFController (kS + kV + kP + kD, voltage comp, boost).
 * shooter1 and shooter2 drive 2 DIFFERENT flywheels -> own target + numbers each
 * (Globals SHOOTER8_1_* / SHOOTER8_2_*). Both motors RUN_WITHOUT_ENCODER (the encoder still reads).
 *
 * Also per motor: shot tracking (velocity drop after being at speed = a shot -> lastDrop,
 * lastRecoveryMs, shots) and a kV estimate for tuning.
 * Turret: TURRET7_POS (same as TeleOp 7).
 */
public class ShooterSubsystem8 extends ShooterSubsystem {

    private final RobotHardware robot;

    public final VelocityFFController ff1 = new VelocityFFController();
    public final VelocityFFController ff2 = new VelocityFFController();
    public final ShotTracker shot1 = new ShotTracker();
    public final ShotTracker shot2 = new ShotTracker();

    public double target1 = 0, target2 = 0;     // ticks/s
    public double voltageScale = 1;             // NOMINAL / battery (1 = no compensation)
    private double filteredVoltage = Double.NaN;

    public ShooterSubsystem8(RobotHardware robot) {
        super(robot);
        this.robot = robot;
        robot.shooter1.setPower(0);
        robot.shooter2.setPower(0);
        robot.shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // in case a hub-PID OpMode ran before
        robot.shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    // ==================== STATES ====================

    @Override
    public void updateState(SHOOTER state) {
        if (state != shooter) {
            ff1.reset();
            ff2.reset();
        }
        super.updateState(state);
    }

    @Override
    public void updateState(TURRET state) {
        robot.setTurret(TURRET7_POS);
    }

    /** Ready = ON and EACH flywheel within buffer ticks/s of its own target. */
    @Override
    public boolean isReadyToShoot(double buffer) {
        return isOn() && Math.abs(target1 - v1) <= buffer && Math.abs(target2 - v2) <= buffer;
    }

    @Override
    public boolean isReadyToShoot() {
        return isReadyToShoot(SHOOTER8_READY_TOL);
    }

    // ==================== EVERY LOOP ====================

    @Override
    public void periodic() {
        v1 = robot.getShooter1Velocity();
        v2 = robot.getShooter2Velocity();
        velocity = (v1 + v2) / 2;

        // battery voltage, low-pass filtered
        double v = robot.voltageSensor.getVoltage();
        if (Double.isNaN(filteredVoltage)) filteredVoltage = v;
        filteredVoltage += Range.clip(SHOOTER8_VOLTAGE_FILTER, 0, 1) * (v - filteredVoltage);
        voltage = filteredVoltage;
        voltageScale = (SHOOTER8_VOLTAGE_COMP && filteredVoltage > 6.0) ? SHOOTER8_NOMINAL_VOLTAGE / filteredVoltage : 1.0;

        boolean on = shooter == SHOOTER.ON;
        target1 = on ? Math.max(0, SHOOTER8_1_VELOCITY) : 0;
        target2 = on ? Math.max(0, SHOOTER8_2_VELOCITY) : 0;
        target = (target1 + target2) / 2;

        power1 = ff1.update(target1, v1, SHOOTER8_1_kS, SHOOTER8_1_kV, SHOOTER8_1_kP, SHOOTER8_1_kD, SHOOTER8_D_FILTER,
                SHOOTER8_1_BOOST_ENABLED, SHOOTER8_1_BOOST_ENTER, SHOOTER8_1_BOOST_EXIT, SHOOTER8_1_BOOST_POWER, voltageScale);
        power2 = ff2.update(target2, v2, SHOOTER8_2_kS, SHOOTER8_2_kV, SHOOTER8_2_kP, SHOOTER8_2_kD, SHOOTER8_D_FILTER,
                SHOOTER8_2_BOOST_ENABLED, SHOOTER8_2_BOOST_ENTER, SHOOTER8_2_BOOST_EXIT, SHOOTER8_2_BOOST_POWER, voltageScale);
        robot.shooter1.setPower(power1);
        robot.shooter2.setPower(power2);

        shot1.update(target1, v1);
        shot2.update(target2, v2);
    }

    // ==================== TUNING HELPERS ====================

    /** kV that would hold the current speed with zero error, or NaN when not at speed / boosting. */
    public double kvEstimate1() {
        return kvEstimate(target1, v1, power1, SHOOTER8_1_kS, ff1.boosting);
    }

    public double kvEstimate2() {
        return kvEstimate(target2, v2, power2, SHOOTER8_2_kS, ff2.boosting);
    }

    private double kvEstimate(double target, double actual, double power, double kS, boolean boosting) {
        if (target <= 0 || actual < 200 || boosting || Math.abs(target - actual) >= SHOOTER8_READY_TOL || voltageScale <= 0) {
            return Double.NaN;
        }
        return (power / voltageScale - kS) / actual;
    }

    /** Velocity drop after being at speed = a shot; times how long it takes to get back to speed. */
    public static class ShotTracker {
        public double lastDrop = 0, lastRecoveryMs = 0;
        public int shots = 0;
        private boolean wasReady = false, inDrop = false;
        private double dropMinVel = 0;
        private final ElapsedTime dropTimer = new ElapsedTime();

        void update(double target, double actual) {
            if (target <= 0) {
                wasReady = false;
                inDrop = false;
                return;
            }
            double err = target - actual;
            if (!inDrop) {
                // once at speed, stay "armed" until a real drop comes - the speed falls in
                // 20 t/s steps (1180 -> 1140 -> 1080), so it is not always ready the loop before
                if (Math.abs(err) < SHOOTER8_READY_TOL) wasReady = true;
                if (wasReady && err > SHOOTER8_DROP_DETECT) {
                    inDrop = true;
                    dropMinVel = actual;
                    dropTimer.reset();
                }
            } else {
                dropMinVel = Math.min(dropMinVel, actual);
                if (Math.abs(err) < SHOOTER8_READY_TOL) {
                    inDrop = false;
                    wasReady = true;
                    lastDrop = target - dropMinVel;
                    lastRecoveryMs = dropTimer.milliseconds();
                    shots++;
                }
            }
        }
    }
}
