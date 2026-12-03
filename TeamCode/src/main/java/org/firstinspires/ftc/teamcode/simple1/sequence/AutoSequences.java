package org.firstinspires.ftc.teamcode.simple1.sequence;

import static org.firstinspires.ftc.teamcode.simple1.Globals.ALL_BROKEN_S;
import static org.firstinspires.ftc.teamcode.simple1.Globals.CLEAR_S;
import static org.firstinspires.ftc.teamcode.simple1.Globals.FEED_DELAY_S;
import static org.firstinspires.ftc.teamcode.simple1.Globals.SHOT_MAX_S;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.ParallelRaceGroup;
import com.arcrobotics.ftclib.command.RunCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.simple1.commands.WaitForSensorCommand;
import org.firstinspires.ftc.teamcode.simple1.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.simple1.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.simple1.subsystems.IntakeSubsystem.FEEDER;
import org.firstinspires.ftc.teamcode.simple1.subsystems.IntakeSubsystem.INTAKE;
import org.firstinspires.ftc.teamcode.simple1.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.simple1.subsystems.ShooterSubsystem.FLAP;
import org.firstinspires.ftc.teamcode.simple1.subsystems.ShooterSubsystem.SERVO2;
import org.firstinspires.ftc.teamcode.simple1.subsystems.ShooterSubsystem.SHOOTER;

/*
 * Auto building blocks (intakeseq / shootseq style). Same beam rules as TeleOp 7 / 8:
 *   intake : flap CLOSED, intake + feeder ON, feeder OFF while b2 + b3 are broken,
 *            done when b1-b4 are all broken for ALL_BROKEN_S (or the timeout) -> both OFF
 *   shoot  : flap OPEN, FEED_DELAY_S later intake + feeder SLOW (0.5),
 *            done when b1-b4 are all clear for CLEAR_S (or SHOT_MAX_S) -> both OFF, flap CLOSED
 * The flywheel is NOT switched off after a shot (ready for the next one).
 */
public class AutoSequences {

    // ==================== BEAMS ====================

    public static boolean allBroken(RobotHardware robot) {
        return robot.isB1Broken() && robot.isB2Broken() && robot.isB3Broken() && robot.isB4Broken();
    }

    public static boolean allClear(RobotHardware robot) {
        return !robot.isB1Broken() && !robot.isB2Broken() && !robot.isB3Broken() && !robot.isB4Broken();
    }

    // ==================== SHOOTER ====================

    public static Command spinUp(ShooterSubsystem shooterSS) {
        return shooterSS.SHOOTERCommand(SHOOTER.ON);
    }

    /** Wait until both flywheels are at speed, at most timeoutS. */
    public static Command waitForSpeed(ShooterSubsystem shooterSS, double timeoutS) {
        return new WaitForSensorCommand(shooterSS::isReadyToShoot, (long) (timeoutS * 1000));
    }

    public static Command turret(RobotHardware robot, double position) {
        return new InstantCommand(() -> robot.setTurret(position));
    }

    // ==================== INTAKE ====================

    /** Flap CLOSED, intake + feeder ON (no waiting). */
    public static Command intakeOn(IntakeSubsystem intakeSS, ShooterSubsystem shooterSS) {
        return new ParallelCommandGroup(
                shooterSS.FLAPCommand(FLAP.CLOSE),
                intakeSS.INTAKECommand(INTAKE.ON),
                intakeSS.FEEDERCommand(FEEDER.ON)
        );
    }

    public static Command intakeOff(IntakeSubsystem intakeSS) {
        return new ParallelCommandGroup(
                intakeSS.INTAKECommand(INTAKE.OFF),
                intakeSS.FEEDERCommand(FEEDER.OFF)
        );
    }

    /**
     * Intake until FULL: intake + feeder ON, feeder OFF while b2 + b3 are broken,
     * ends when all 4 beams are broken for ALL_BROKEN_S or after timeoutS. Then both OFF.
     */
    public static Command intakeUntilFull(RobotHardware robot, IntakeSubsystem intakeSS,
                                          ShooterSubsystem shooterSS, double timeoutS) {
        return new SequentialCommandGroup(
                intakeOn(intakeSS, shooterSS),
                new ParallelRaceGroup(
                        new WaitForSensorCommand(() -> allBroken(robot),
                                (long) (timeoutS * 1000), (long) (ALL_BROKEN_S * 1000)),
                        // feeder rule, every loop until the race ends
                        new RunCommand(() -> intakeSS.updateState(
                                robot.isB2Broken() && robot.isB3Broken() ? FEEDER.OFF : FEEDER.ON))
                ),
                intakeOff(intakeSS)
        );
    }

    // ==================== SHOOT ====================

    /** Shoot everything inside (shooter must already be ON). */
    public static Command shootAll(RobotHardware robot, IntakeSubsystem intakeSS, ShooterSubsystem shooterSS) {
        return new SequentialCommandGroup(
                shooterSS.FLAPCommand(FLAP.OPEN),
                new WaitCommand((long) (FEED_DELAY_S * 1000)),
                new ParallelCommandGroup(
                        intakeSS.INTAKECommand(INTAKE.SLOW),
                        intakeSS.FEEDERCommand(FEEDER.SLOW)
                ),
                new WaitForSensorCommand(() -> allClear(robot),
                        (long) (SHOT_MAX_S * 1000), (long) (CLEAR_S * 1000)),
                intakeOff(intakeSS),
                shooterSS.FLAPCommand(FLAP.CLOSE)
        );
    }

    // ==================== SERVO2 / EVERYTHING ====================

    public static Command servo2Down(ShooterSubsystem shooterSS) {
        return shooterSS.SERVO2Command(SERVO2.OPEN);   // down = OPEN (same as simple/AutoCommands)
    }

    public static Command servo2Up(ShooterSubsystem shooterSS) {
        return shooterSS.SERVO2Command(SERVO2.CLOSE);
    }

    /** Shooter OFF, intake + feeder OFF, flap CLOSED. */
    public static Command stopAll(IntakeSubsystem intakeSS, ShooterSubsystem shooterSS) {
        return new ParallelCommandGroup(
                shooterSS.SHOOTERCommand(SHOOTER.OFF),
                intakeOff(intakeSS),
                shooterSS.FLAPCommand(FLAP.CLOSE)
        );
    }
}
