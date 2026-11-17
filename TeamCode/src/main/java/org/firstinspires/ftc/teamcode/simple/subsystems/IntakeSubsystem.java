package org.firstinspires.ftc.teamcode.simple.subsystems;

import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.FEEDER_POWER;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.FULL_SPEED_POWER;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.INTAKE_POWER;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.REVERSE_POWER;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOT_FEEDER_POWER;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOT_FEED_DELAY_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOT_FLAP_CLOSE_S;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOT_INTAKE_POWER;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOT_REVERSE_POWER;
import static org.firstinspires.ftc.teamcode.simple.SimpleSettings.SHOOT_REVERSE_S;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.simple.SimpleHardware;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Flap;

/*
 * INTAKE SUBSYSTEM
 *
 * Owns: the intake motor and the feeder motor. The intake pulls IN with NEGATIVE power.
 *
 *   Intake   OFF / ON / FULL_SPEED
 *   Shot     IDLE / KICKBACK / WAIT / FEEDING / PAUSED    (the LB shot, step by step)
 *   reversing = true while X is held (beats everything else)
 *
 * THE SHOT (LB), a state machine:
 *
 *   KICKBACK  feeder goes backwards a little        until SHOOT_REVERSE_S
 *   WAIT      nothing moves, flap is opening        until SHOOT_FEED_DELAY_S
 *   FEEDING   intake + feeder push pieces into the shooter
 *   PAUSED    feeding stopped while the shooter servos move (shooter.feedReady() is false)
 *
 *   FEEDING and PAUSED switch back and forth with shooter.feedReady().
 *   SHOOT_FLAP_CLOSE_S after LB the shot ends by itself and the flap closes.
 *
 * Who decides the power (highest first):  reversing  >  shot  >  intake state
 */
public class IntakeSubsystem {

    public enum Intake { OFF, ON, FULL_SPEED }
    public enum Shot { IDLE, KICKBACK, WAIT, FEEDING, PAUSED }

    // volatile: the sensor thread reads these too
    public volatile Intake intake = Intake.OFF;
    public volatile Shot shot = Shot.IDLE;
    public volatile boolean reversing = false;

    // pollen count - only updated in autonomous (see SensorThread.countPollen)
    public final PollenCounter pollen = new PollenCounter();

    // numbers for telemetry
    public double intakePower = 0, feederPower = 0;

    private final SimpleHardware robot;
    private final ShooterSubsystem shooter;
    private final ElapsedTime shotTimer = new ElapsedTime();   // time since LB started the shot

    public IntakeSubsystem(SimpleHardware robot, ShooterSubsystem shooter) {
        this.robot = robot;
        this.shooter = shooter;
    }

    // ==================== INTAKE ====================

    public void setIntake(Intake newState) {
        intake = newState;
    }

    public boolean isRunning() {
        return intake != Intake.OFF;
    }

    public void startReverse() {
        reversing = true;
    }

    public void stopReverse() {
        reversing = false;
    }

    /** Both limit switches pressed = a nectar is inside. */
    public boolean nectarInside() {
        return robot.isLimit1Pressed() && robot.isLimit2Pressed();
    }

    // ==================== SHOT ====================

    /** KICKBACK starts a shot (intake off, timer starts). IDLE ends it. */
    public void setShot(Shot newState) {
        if (newState == Shot.KICKBACK) {
            intake = Intake.OFF;
            setPowers(0, 0);
            shotTimer.reset();
        }
        shot = newState;
    }

    public boolean isShooting() {
        return shot != Shot.IDLE;
    }

    /** Seconds since LB started this shot (0 when not shooting). */
    public double shotSeconds() {
        if (!isShooting()) return 0;
        return shotTimer.seconds();
    }

    /** True when a shot is running but the feeding must be stopped right now. */
    public boolean feedBlocked() {
        Shot s = shot;
        return s == Shot.WAIT
                || s == Shot.PAUSED
                || (s == Shot.FEEDING && !shooter.feedReady());
    }

    // ==================== EVERY LOOP ====================

    public void periodic() {
        updateShot();

        if (reversing) {
            setPowers(REVERSE_POWER, -REVERSE_POWER);
        } else if (isShooting()) {
            setShotPowers();
        } else {
            setIntakePowers();
        }
    }

    // moves the shot to the next step when its time comes
    private void updateShot() {
        if (!isShooting()) return;
        double t = shotSeconds();

        // the whole shot ends SHOOT_FLAP_CLOSE_S after LB
        if (SHOOT_FLAP_CLOSE_S > 0 && t >= SHOOT_FLAP_CLOSE_S) {
            setShot(Shot.IDLE);
            shooter.setFlap(Flap.CLOSE);
            return;
        }

        switch (shot) {
            case KICKBACK:
                if (t >= SHOOT_REVERSE_S) {
                    shot = Shot.WAIT;
                }
                break;
            case WAIT:
                if (t >= SHOOT_FEED_DELAY_S) {
                    if (shooter.feedReady()) {
                        shot = Shot.FEEDING;
                    } else {
                        shot = Shot.PAUSED;
                    }
                }
                break;
            case FEEDING:
                if (!shooter.feedReady()) {
                    shot = Shot.PAUSED;
                }
                break;
            case PAUSED:
                if (shooter.feedReady()) {
                    shot = Shot.FEEDING;
                }
                break;
            default:
                break;
        }
    }

    private void setShotPowers() {
        switch (shot) {
            case KICKBACK:
                setPowers(0, -SHOOT_REVERSE_POWER);
                break;
            case FEEDING:
                setPowers(-SHOOT_INTAKE_POWER, SHOOT_FEEDER_POWER);
                break;
            default:   // WAIT, PAUSED
                setPowers(0, 0);
                break;
        }
    }

    private void setIntakePowers() {
        switch (intake) {
            case ON:
                // the pollen count can stop the motors (auto only - in TeleOp the count stays 0)
                double intakeMotor = -INTAKE_POWER;
                double feederMotor = FEEDER_POWER;
                if (pollen.isFull()) {
                    intakeMotor = 0;
                    feederMotor = 0;
                } else if (pollen.isFeederFull()) {
                    feederMotor = 0;
                }
                setPowers(intakeMotor, feederMotor);
                break;
            case FULL_SPEED:
                setPowers(-FULL_SPEED_POWER, FULL_SPEED_POWER);
                break;
            default:   // OFF
                setPowers(0, 0);
                break;
        }
    }

    private void setPowers(double intakeMotorPower, double feederMotorPower) {
        intakePower = intakeMotorPower;
        feederPower = feederMotorPower;
        robot.intake.setPower(intakeMotorPower);
        robot.feeder.setPower(feederMotorPower);
    }

    public void stop() {
        intake = Intake.OFF;
        shot = Shot.IDLE;
        reversing = false;
        setPowers(0, 0);
    }
}
