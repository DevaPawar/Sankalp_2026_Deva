package org.firstinspires.ftc.teamcode.simple1.subsystems;

import static org.firstinspires.ftc.teamcode.simple1.Globals.*;

import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.simple1.hardware.RobotHardware;

/*
 * Intake + feeder. Each motor has a state; periodic() turns the states into powers every loop.
 * reversing (X held) beats every state. The intake pulls IN with NEGATIVE power.
 */
public class IntakeSubsystem extends SubsystemBase {

    public enum INTAKE { OFF, ON, SHOOT, SLOW, PURGE }   // SLOW = TeleOp 7 shooting (SLOW_INTAKE_POWER)
    public enum FEEDER { OFF, ON, SHOOT, SLOW, PURGE }   // SLOW = TeleOp 7 shooting (SLOW_FEEDER_POWER)

    public INTAKE intake = INTAKE.OFF;
    public FEEDER feeder = FEEDER.OFF;
    public boolean reversing = false;

    public double intakePower = 0, feederPower = 0;   // for telemetry

    private final RobotHardware robot;

    public IntakeSubsystem(RobotHardware robot) {
        this.robot = robot;
    }

    // ==================== STATES ====================

    // the new power is sent right away (same loop), not only at the next periodic()
    public void updateState(INTAKE state) { intake = state; applyPowers(); }
    public void updateState(FEEDER state) { feeder = state; applyPowers(); }

    public InstantCommand INTAKECommand(INTAKE state) {
        return new InstantCommand(() -> updateState(state));
    }

    public InstantCommand FEEDERCommand(FEEDER state) {
        return new InstantCommand(() -> updateState(state));
    }

    // ==================== EVERY LOOP ====================

    @Override
    public void periodic() {
        applyPowers();
    }

    private void applyPowers() {
        if (reversing) {
            setPowers(REVERSE_POWER, -REVERSE_POWER);
            return;
        }
        setPowers(intakePowerFor(intake), feederPowerFor(feeder));
    }

    private static double intakePowerFor(INTAKE s) {
        switch (s) {
            case ON:    return -INTAKE_POWER;
            case SHOOT: return -SHOOT_INTAKE_POWER;
            case SLOW:  return -SLOW_INTAKE_POWER;
            case PURGE: return -PURGE_POWER;
            default:    return 0;
        }
    }

    private static double feederPowerFor(FEEDER s) {
        switch (s) {
            case ON:    return FEEDER_POWER;
            case SHOOT: return SHOOT_FEEDER_POWER;
            case SLOW:  return SLOW_FEEDER_POWER;
            case PURGE: return PURGE_POWER;
            default:    return 0;
        }
    }

    private void setPowers(double intakeMotor, double feederMotor) {
        intakePower = intakeMotor;
        feederPower = feederMotor;
        robot.intake.setPower(intakeMotor);
        robot.feeder.setPower(feederMotor);
    }

    public void stop() {
        intake = INTAKE.OFF;
        feeder = FEEDER.OFF;
        reversing = false;
        setPowers(0, 0);
    }
}
