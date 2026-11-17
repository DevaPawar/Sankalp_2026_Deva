package org.firstinspires.ftc.teamcode.simple.commands;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.parallel;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.simple.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.simple.subsystems.IntakeSubsystem.Intake;
import org.firstinspires.ftc.teamcode.simple.subsystems.IntakeSubsystem.Shot;
import org.firstinspires.ftc.teamcode.simple.subsystems.SensorThread;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Flap;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Flywheel;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Mode;
import org.firstinspires.ftc.teamcode.simple.subsystems.ShooterSubsystem.Servo2;

/*
 * WHAT EACH BUTTON DOES, as Ivy commands.
 *
 * The 3 Ivy pieces used here:
 *   instant(() -> ...)              run this code once, then the command is done
 *   parallel(a, b, c)               start a, b and c together (all in the same loop)
 *   conditional(test, yes, no)      when the command starts, check test, then run yes or no
 *
 * Every command is made fresh when a button is pressed, then the TeleOp gives it to
 * Scheduler.schedule(...). Scheduler.execute() (once per loop) runs it.
 *
 * Every small command only changes ONE thing, so the order inside parallel() does not matter.
 */
public class RobotCommands {

    // ==================== START OF TELEOP ====================

    /** Shooter off, POLLEN, flap + servo2 closed, intake off, no shot. */
    public static Command startPositions(IntakeSubsystem intake, ShooterSubsystem shooter) {
        return parallel(
                instant(() -> shooter.setFlywheel(Flywheel.OFF)),
                instant(() -> shooter.setFlap(Flap.OPEN)),
                instant(() -> shooter.setServo2(Servo2.CLOSE)),
                instant(() -> shooter.forceMode(Mode.POLLEN)),
                instant(() -> intake.setIntake(Intake.OFF)),
                instant(() -> intake.setShot(Shot.IDLE))
        );
    }

    // ==================== INTAKE ====================

    /** A: intake running -> turn it off. Stopped -> start it. */
    public static Command intakeToggle(IntakeSubsystem intake, ShooterSubsystem shooter) {
        return conditional(intake::isRunning,
                instant(() -> intake.setIntake(Intake.OFF)),
                intakeStart(intake, shooter)
        );
    }

    /** Start intaking: pollen count to 0, end any shot, close the flap, pick the mode from what is inside, intake ON. */
    public static Command intakeStart(IntakeSubsystem intake, ShooterSubsystem shooter) {
        return parallel(
                instant(intake.pollen::reset),
                instant(() -> intake.setShot(Shot.IDLE)),
                instant(() -> shooter.setFlap(Flap.CLOSE)),
                conditional(intake::nectarInside,
                        instant(() -> shooter.setMode(Mode.NECTAR, true)),
                        instant(() -> shooter.setMode(Mode.POLLEN, false))),
                instant(() -> intake.setIntake(Intake.ON))
        );
    }

    /** Dpad left: stop the intake. If it was at full speed, also close the flap. */
    public static Command intakeStop(IntakeSubsystem intake, ShooterSubsystem shooter) {
        return conditional(() -> intake.intake == Intake.FULL_SPEED,
                parallel(
                        instant(() -> shooter.setFlap(Flap.CLOSE)),
                        instant(() -> intake.setIntake(Intake.OFF))
                ),
                instant(() -> intake.setIntake(Intake.OFF))
        );
    }

    /** Dpad right: full speed feed with the flap open. Only when stopped and not shooting. */
    public static Command fullSpeed(IntakeSubsystem intake, ShooterSubsystem shooter) {
        return conditional(() -> intake.isRunning() || intake.isShooting(),
                doNothing(),
                parallel(
                        instant(() -> shooter.setFlap(Flap.OPEN)),
                        instant(() -> intake.setIntake(Intake.FULL_SPEED))
                )
        );
    }

    /** X pressed: intake + feeder backwards. */
    public static Command reverseStart(IntakeSubsystem intake) {
        return instant(intake::startReverse);
    }

    /** X released: stop going backwards. */
    public static Command reverseStop(IntakeSubsystem intake) {
        return instant(intake::stopReverse);
    }

    // ==================== SHOOTER ====================

    /** B: shooter on / off. Also ends a shot, stops the intake, goes back to POLLEN. */
    public static Command shooterToggle(IntakeSubsystem intake, ShooterSubsystem shooter) {
        return parallel(
                instant(shooter::toggleFlywheel),
                instant(() -> intake.setShot(Shot.IDLE)),
                instant(() -> intake.setIntake(Intake.OFF)),
                instant(() -> shooter.setMode(Mode.POLLEN, false))
        );
    }

    /** BACK: POLLEN <-> NECTAR. */
    public static Command modeToggle(ShooterSubsystem shooter) {
        return instant(shooter::toggleMode);
    }

    /** Dpad up / down: servo2. */
    public static Command servo2(ShooterSubsystem shooter, Servo2 state) {
        return instant(() -> shooter.setServo2(state));
    }

    // ==================== SHOOTING (LB) ====================

    /** LB: shooting -> stop. Not shooting -> start a shot. */
    public static Command shoot(IntakeSubsystem intake, ShooterSubsystem shooter, SensorThread sensors) {
        return conditional(intake::isShooting,
                stopShooting(intake, shooter),
                shootStart(intake, shooter, sensors)
        );
    }

    /**
     * Start a shot: pollen count to 0, shooter ON, NECTAR if a nectar is on the switches,
     * flap OPEN, shot = KICKBACK. After that the IntakeSubsystem runs the shot steps by itself.
     */
    public static Command shootStart(IntakeSubsystem intake, ShooterSubsystem shooter, SensorThread sensors) {
        return parallel(
                instant(intake.pollen::reset),
                instant(() -> shooter.setFlywheel(Flywheel.ON)),
                conditional(() -> sensors.nectarAtSwitch,
                        instant(() -> shooter.setMode(Mode.NECTAR, true)),
                        doNothing()),
                instant(() -> intake.setShot(Shot.KICKBACK)),
                instant(() -> shooter.setFlap(Flap.OPEN))
        );
    }

    /** End a shot: feeding stops, intake off, flap closed. The flywheel keeps spinning. */
    public static Command stopShooting(IntakeSubsystem intake, ShooterSubsystem shooter) {
        return parallel(
                instant(() -> intake.setShot(Shot.IDLE)),
                instant(() -> intake.setIntake(Intake.OFF)),
                instant(() -> shooter.setFlap(Flap.CLOSE))
        );
    }

    // ==================== HELPER ====================

    /** A command that does nothing - used as the "no" side of a conditional. */
    private static Command doNothing() {
        return instant(() -> { });
    }
}
