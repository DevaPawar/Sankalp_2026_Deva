package org.firstinspires.ftc.teamcode.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.simple.SimpleSettings;

/*
 * ============================== TEST: FLAP SERVO ==============================
 *
 * Command based (FTCLib) test for the "flap" servo.
 * On START the flap goes to START_POS (0.5). Nothing moves during INIT.
 * Use it to find good flapOpen / flapClose values, then type them into SimpleSettings.
 *
 * ---------------------------------- GAMEPAD 1 ----------------------------------
 *   A               go to START_POS (0.5)
 *   Dpad up         +STEP        (coarse, 0.05)
 *   Dpad down       -STEP
 *   Dpad right      +FINE_STEP   (fine, 0.01)
 *   Dpad left       -FINE_STEP
 *   Y               go to SimpleSettings.flapOpen
 *   B               go to SimpleSettings.flapClose
 */
@Config
@TeleOp(name = "TEST: Flap Servo", group = "Test")
public class FlapServoTest extends CommandOpMode {

    // ------------------------------ dashboard tunables ------------------------------
    public static double START_POS = 0.5;
    public static double STEP = 0.05;
    public static double FINE_STEP = 0.01;

    private FlapSub flap;
    private GamepadEx gp1;
    private boolean started = false;

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        flap = new FlapSub(hardwareMap);
        gp1 = new GamepadEx(gamepad1);
        register(flap);

        gp1.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(new InstantCommand(() -> flap.set(START_POS), flap));

        gp1.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                .whenPressed(new InstantCommand(() -> flap.step(+STEP), flap));
        gp1.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(new InstantCommand(() -> flap.step(-STEP), flap));
        gp1.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(new InstantCommand(() -> flap.step(+FINE_STEP), flap));
        gp1.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(new InstantCommand(() -> flap.step(-FINE_STEP), flap));

        gp1.getGamepadButton(GamepadKeys.Button.Y)
                .whenPressed(new InstantCommand(() -> flap.set(SimpleSettings.flapOpen), flap));
        gp1.getGamepadButton(GamepadKeys.Button.B)
                .whenPressed(new InstantCommand(() -> flap.set(SimpleSettings.flapClose), flap));

        telemetry.addLine("Flap Servo Test ready - flap goes to " + START_POS + " on START");
        telemetry.update();
    }

    @Override
    public void run() {
        if (!started) {             // first loop after START
            flap.set(START_POS);
            started = true;
        }
        super.run();

        telemetry.addData("flap pos", "%.3f", flap.pos);
        telemetry.addLine("A 0.5 | dpad up/down +/-" + STEP + " | dpad right/left +/-" + FINE_STEP);
        telemetry.addData("Y flapOpen", "%.3f", SimpleSettings.flapOpen);
        telemetry.addData("B flapClose", "%.3f", SimpleSettings.flapClose);
        telemetry.update();
    }

    /** The flap servo, remembers the position it was last sent. */
    public static class FlapSub extends SubsystemBase {

        private final Servo servo;
        double pos = Double.NaN;   // NaN until the first set()

        public FlapSub(HardwareMap hw) {
            servo = hw.get(Servo.class, "flap");
        }

        public void set(double p) {
            pos = Math.round(Range.clip(p, 0.0, 1.0) * 1000.0) / 1000.0;   // no 0.55000000001
            servo.setPosition(pos);
        }

        public void step(double delta) {
            set((Double.isNaN(pos) ? START_POS : pos) + delta);
        }
    }
}
