package org.firstinspires.ftc.teamcode.simple1.sequences;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;

import org.firstinspires.ftc.teamcode.simple1.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.simple1.subsystems.ShooterSubsystem;

/** Start positions: shooter off, intake + feeder off, flap CLOSED, servo2 closed, hood / adjust / turret at their positions. */
public class InitSequence {

    public static Command initSequence(IntakeSubsystem intakeSS, ShooterSubsystem shooterSS) {
        return new ParallelCommandGroup(
                shooterSS.SHOOTERCommand(ShooterSubsystem.SHOOTER.OFF),
                shooterSS.FLAPCommand(ShooterSubsystem.FLAP.CLOSE),
                shooterSS.SERVO2Command(ShooterSubsystem.SERVO2.CLOSE),
                shooterSS.HOODCommand(ShooterSubsystem.HOOD.POLLEN),
                shooterSS.TURRETCommand(ShooterSubsystem.TURRET.TELE),
                intakeSS.INTAKECommand(IntakeSubsystem.INTAKE.OFF),
                intakeSS.FEEDERCommand(IntakeSubsystem.FEEDER.OFF)
        );
    }
}
