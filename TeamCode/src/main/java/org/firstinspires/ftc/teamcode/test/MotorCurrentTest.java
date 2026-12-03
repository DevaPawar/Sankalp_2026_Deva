package org.firstinspires.ftc.teamcode.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.RunCommand;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/*
 * ============================== TEST: MOTOR CURRENT ==============================
 *
 * Command based (FTCLib) TeleOp to measure the current draw of the drive motors
 * (fl, fr, bl, br), the intake motor and the shooter feeder motor. Shows live amps,
 * peak amps and battery voltage on the Driver Station and FTC Dashboard.
 *
 * Drive is a plain robot-centric mecanum drive (no Pedro), so nothing but the motors
 * is in the loop. Motor names + directions match pedro/Constants and SimpleHardware.
 *
 * Intake (gamepad 1) and feeder (gamepad 2) use the SAME buttons and the same two modes.
 * (intake + feeder pull IN with NEGATIVE power)
 *
 * ---------------------------------- GAMEPAD 1 ----------------------------------
 *   DRIVE
 *     Left stick           drive / strafe
 *     Right stick x        turn
 *     Left bumper (hold)   slow drive (x SLOW_SCALE)
 *
 *   INTAKE
 *     BACK                 switch mode: DIRECT <-> STEP   (motor stops on switch)
 *     DIRECT mode          Y = +1    X = 0    A = -1
 *     STEP mode            Dpad up = +STEP    Dpad down = -STEP    X = 0
 *
 *   Right stick click      reset ALL peak currents
 *
 * ---------------------------------- GAMEPAD 2 ----------------------------------
 *   SHOOTER FEEDER
 *     BACK                 switch mode: DIRECT <-> STEP   (motor stops on switch)
 *     DIRECT mode          Y = +1    X = 0    A = -1
 *     STEP mode            Dpad up = +STEP    Dpad down = -STEP    X = 0
 */
@Config
@TeleOp(name = "TEST: Motor Current (Drive + Intake + Feeder)", group = "Test")
public class MotorCurrentTest extends CommandOpMode {

    // ------------------------------ dashboard tunables ------------------------------
    public static double STEP = 0.1;          // STEP mode increment
    public static double SLOW_SCALE = 0.4;    // drive multiplier while LB is held
    public static double TURN_SCALE = 1.0;    // turn multiplier

    private DriveSub drive;
    private PowerTestMotor intake, feeder;
    private GamepadEx gp1, gp2;
    private VoltageSensor battery;
    private final ElapsedTime loopTimer = new ElapsedTime();

    // =====================================================================================
    //                                       INIT
    // =====================================================================================

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        drive = new DriveSub(hardwareMap);
        intake = new PowerTestMotor(hardwareMap, "intake");   // same direction as SimpleHardware
        feeder = new PowerTestMotor(hardwareMap, "feeder");
        battery = hardwareMap.voltageSensor.iterator().next();
        gp1 = new GamepadEx(gamepad1);
        gp2 = new GamepadEx(gamepad2);

        register(drive, intake, feeder);

        // ---------- drive (default command, runs every loop) ----------
        drive.setDefaultCommand(new RunCommand(() -> {
            double scale = gp1.getButton(GamepadKeys.Button.LEFT_BUMPER) ? SLOW_SCALE : 1.0;
            drive.drive(
                    gp1.getLeftY() * scale,             // GamepadEx already flips y (up = +)
                    gp1.getLeftX() * scale,
                    gp1.getRightX() * scale * TURN_SCALE);
        }, drive));

        // ---------- intake on gamepad 1, feeder on gamepad 2 (same buttons) ----------
        bindPowerControls(gp1, intake);
        bindPowerControls(gp2, feeder);

        gp1.getGamepadButton(GamepadKeys.Button.RIGHT_STICK_BUTTON)
                .whenPressed(new InstantCommand(() -> {
                    drive.resetPeaks();
                    intake.resetPeak();
                    feeder.resetPeak();
                }));

        telemetry.addLine("Motor Current Test ready");
        telemetry.addLine("GP1 = drive + intake | GP2 = feeder");
        telemetry.addLine("BACK = mode | DIRECT: Y +1, X 0, A -1 | STEP: dpad up/down, X 0");
        telemetry.update();
    }

    /** The DIRECT / STEP buttons, identical for every PowerTestMotor. */
    private void bindPowerControls(GamepadEx gp, PowerTestMotor m) {
        gp.getGamepadButton(GamepadKeys.Button.BACK)
                .whenPressed(new InstantCommand(m::toggleMode, m));

        // DIRECT mode
        gp.getGamepadButton(GamepadKeys.Button.Y)
                .whenPressed(new InstantCommand(() -> m.direct(1), m));
        gp.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(new InstantCommand(() -> m.direct(-1), m));

        // STEP mode
        gp.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                .whenPressed(new InstantCommand(() -> m.step(+STEP), m));
        gp.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(new InstantCommand(() -> m.step(-STEP), m));

        // both modes
        gp.getGamepadButton(GamepadKeys.Button.X)
                .whenPressed(new InstantCommand(m::stop, m));
    }

    // =====================================================================================
    //                                       LOOP
    // =====================================================================================

    @Override
    public void run() {
        super.run();   // runs the scheduler -> buttons, drive default command, periodic()

        telemetry.addData("Battery", "%.2f V", battery.getVoltage());
        telemetry.addData("Loop", "%.0f ms", loopTimer.milliseconds());
        loopTimer.reset();

        telemetry.addLine("------------- DRIVE (GP1) -------------");
        for (int i = 0; i < DriveSub.NAMES.length; i++) {
            telemetry.addData(DriveSub.NAMES[i], "pwr %5.2f | %5.2f A | peak %5.2f A",
                    drive.power[i], drive.amps[i], drive.peak[i]);
        }
        telemetry.addData("drive total", "%5.2f A | peak %5.2f A", drive.total, drive.totalPeak);

        telemetry.addLine("------------- INTAKE (GP1) -------------");
        addMotorTelemetry(intake);
        telemetry.addLine("------------- FEEDER (GP2) -------------");
        addMotorTelemetry(feeder);

        telemetry.addLine("GP1 RS click = reset peaks");
        telemetry.update();
    }

    private void addMotorTelemetry(PowerTestMotor m) {
        telemetry.addData(m.name + " mode", m.mode == PowerTestMotor.Mode.DIRECT
                ? "DIRECT (Y +1, X 0, A -1)" : "STEP (dpad up/down +/-" + STEP + ", X 0)");
        telemetry.addData(m.name, "pwr %5.2f | %5.2f A | peak %5.2f A", m.power, m.amps, m.peak);
    }

    @Override
    public void reset() {
        if (drive != null) drive.drive(0, 0, 0);
        if (intake != null) intake.stop();
        if (feeder != null) feeder.stop();
        super.reset();
    }

    // =====================================================================================
    //                                    SUBSYSTEMS
    // =====================================================================================

    /** Robot-centric mecanum drive that also reads each motor's current. */
    public static class DriveSub extends SubsystemBase {

        static final String[] NAMES = {"fl", "fr", "bl", "br"};
        private final DcMotorEx[] motors = new DcMotorEx[NAMES.length];

        final double[] power = new double[NAMES.length];
        final double[] amps = new double[NAMES.length];
        final double[] peak = new double[NAMES.length];
        double total = 0, totalPeak = 0;

        public DriveSub(HardwareMap hw) {
            for (int i = 0; i < NAMES.length; i++) {
                motors[i] = hw.get(DcMotorEx.class, NAMES[i]);
                motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            // same as pedro/Constants: left FORWARD, right REVERSE
            motors[0].setDirection(DcMotorSimple.Direction.FORWARD);   // fl
            motors[1].setDirection(DcMotorSimple.Direction.REVERSE);   // fr
            motors[2].setDirection(DcMotorSimple.Direction.FORWARD);   // bl
            motors[3].setDirection(DcMotorSimple.Direction.REVERSE);   // br
        }

        /** forward + = ahead, strafe + = right, turn + = clockwise. */
        public void drive(double forward, double strafe, double turn) {
            double fl = forward + strafe + turn;
            double fr = forward - strafe - turn;
            double bl = forward - strafe + turn;
            double br = forward + strafe - turn;

            double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                    Math.max(Math.abs(bl), Math.abs(br))));
            power[0] = fl / max;
            power[1] = fr / max;
            power[2] = bl / max;
            power[3] = br / max;

            for (int i = 0; i < motors.length; i++) motors[i].setPower(power[i]);
        }

        public void resetPeaks() {
            for (int i = 0; i < peak.length; i++) peak[i] = 0;
            totalPeak = 0;
        }

        @Override
        public void periodic() {
            total = 0;
            for (int i = 0; i < motors.length; i++) {
                amps[i] = motors[i].getCurrent(CurrentUnit.AMPS);
                peak[i] = Math.max(peak[i], amps[i]);
                total += amps[i];
            }
            totalPeak = Math.max(totalPeak, total);
        }
    }

    /** One motor with DIRECT (0 / +1 / -1) and STEP (+/- STEP) modes. Used for intake and feeder. */
    public static class PowerTestMotor extends SubsystemBase {

        public enum Mode { DIRECT, STEP }

        final String name;
        private final DcMotorEx motor;
        Mode mode = Mode.DIRECT;
        double power = 0, amps = 0, peak = 0;

        public PowerTestMotor(HardwareMap hw, String name) {
            this.name = name;
            motor = hw.get(DcMotorEx.class, name);
            motor.setDirection(DcMotorSimple.Direction.FORWARD);   // intake + feeder are FORWARD in SimpleHardware
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        public void toggleMode() {
            mode = (mode == Mode.DIRECT) ? Mode.STEP : Mode.DIRECT;
            stop();   // never carry power across a mode switch
        }

        /** DIRECT mode only: jump straight to a power. */
        public void direct(double p) {
            if (mode == Mode.DIRECT) set(p);
        }

        /** STEP mode only: add / remove power. */
        public void step(double delta) {
            if (mode == Mode.STEP) set(Math.round((power + delta) * 100.0) / 100.0);   // no 0.30000000004
        }

        public void stop() {
            set(0);
        }

        public void resetPeak() {
            peak = 0;
        }

        private void set(double p) {
            power = Range.clip(p, -1, 1);
            motor.setPower(power);
        }

        @Override
        public void periodic() {
            amps = motor.getCurrent(CurrentUnit.AMPS);
            peak = Math.max(peak, amps);
        }
    }
}
