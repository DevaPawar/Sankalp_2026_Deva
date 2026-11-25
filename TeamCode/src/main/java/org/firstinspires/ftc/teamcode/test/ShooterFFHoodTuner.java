package org.firstinspires.ftc.teamcode.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/*
 * SHOOTER kS / kV / kP TUNER + INCREMENTAL HOOD / ADJUST  -  STANDALONE
 *
 * This OpMode does its OWN hardwareMap setup and has its OWN settings (all below, all on FTC
 * Dashboard under "ShooterFFHoodTuner"). It does not use SimpleHardware / SimpleSettings or any
 * other robot class, so you can copy this one file to another robot and just change the device
 * names / directions below.
 *
 * REQUIRED devices: 2 shooter motors.
 * OPTIONAL devices (looked up with tryGet - if the name is not in the config, that part is
 * simply skipped): hood1, hood2, adjust, flap, intake, feeder, servo2, turret1, turret2.
 * Set a name to "" to skip a device on purpose.
 *
 * CONTROLLER (one per motor, each on its own encoder - the two wheels are separate):
 *
 *   power = (kS * sign(target) + kV * target) / batteryVolts     <- feedforward, in VOLTS
 *         + kP * (target - velocity)                              <- feedback, in power
 *   clipped to 0..1 (never spins backwards)
 *
 *   kS  volts needed just to overcome friction (wheel barely keeps turning)
 *   kV  volts per (tick/s) of speed
 *   kP  extra power per tick/s of error (fixes what the feedforward misses + recovers after a shot)
 *
 * HOW TO TUNE (Dashboard -> ShooterFFHoodTuner, graph target / v1 / v2):
 *   0. Spin up once: v1 and v2 must read POSITIVE. If not, flip ENCODER*_REVERSED.
 *   1. kP1 = kP2 = 0. kS = 0.
 *   2. kS: raise it until the wheel JUST keeps spinning at a very low target (e.g. 100 ticks/s).
 *   3. kV: at your real target, raise/lower kV until velocity settles right on target.
 *      Check at a 2nd speed - if it's off there, kS is wrong.
 *   4. kP: raise until recovery after a shot is fast without oscillating.
 *   5. Hood / adjust: fire real shots (RB) and step the servos until the shot lands.
 *
 * CONTROLS (gamepad1):
 *   A            flywheel on / off
 *   X            intake on / off (to load balls)
 *   RB           FIRE: kickback -> flap open, wait -> feed -> flap closes
 *   BACK         abort shot (stop feeding, close flap)
 *   LB           flap open / close (manual toggle; RB still opens it by itself)
 *   dpad up/down     hood   + / - HOOD_STEP
 *   Y / B            adjust + / - ADJUST_STEP
 *   dpad right/left  target velocity + / - VEL_STEP
 *
 * FIRING DELAYS (so balls fire correctly):
 *   - after RB the feeder kicks back for SHOOT_REVERSE_S, then nothing feeds until SHOOT_FEED_DELAY_S
 *     (flap has time to open).
 *   - every time the hood or adjust servo moves, feeding is held for SERVO_MOVE_S (servo has time
 *     to get there). Moving the hood mid-shot pauses the feed, then it continues.
 *   - the shot ends and the flap closes SHOOT_END_S after RB (0 = never, use BACK).
 */
@Config
@TeleOp(name = "TEST: Shooter kS/kV + Hood", group = "Test")
public class ShooterFFHoodTuner extends OpMode {

    // ==================== DEVICE NAMES (must match the Driver Station config) ====================
    public static String SHOOTER1_NAME = "shooter1";
    public static String SHOOTER2_NAME = "shooter2";
    public static String HOOD1_NAME = "hood1";
    public static String HOOD2_NAME = "hood2";      // "" if the hood has only one servo
    public static String ADJUST_NAME = "adjust";
    public static String FLAP_NAME = "flap";
    public static String INTAKE_NAME = "intake";
    public static String FEEDER_NAME = "feeder";
    public static String SERVO2_NAME = "servo2";
    public static String TURRET1_NAME = "turret1";
    public static String TURRET2_NAME = "turret2";

    // ==================== DIRECTIONS ====================
    // Device names and directions are read at INIT - change them on Dashboard, then re-init.
    public static boolean SHOOTER1_REVERSED = false;
    public static boolean SHOOTER2_REVERSED = true;
    public static boolean ENCODER1_REVERSED = true;    // flip if v1 reads negative while spinning
    public static boolean ENCODER2_REVERSED = false;   // flip if v2 reads negative while spinning
    public static boolean INTAKE_REVERSED = false;
    public static boolean FEEDER_REVERSED = false;

    // ==================== SPEED ====================
    public static double TARGET_VELOCITY = 1110;   // ticks/s
    public static double VEL_STEP = 10;            // dpad left/right step

    // ==================== GAINS ====================
    // shooter1
    public static double kS1 = 0.0;          // volts
    public static double kV1 = 0.00456;      // volts per tick/s   (old kF 0.00038 * 12)
    public static double kP1 = 0.001;        // power per tick/s of error
    // shooter2
    public static double kS2 = 0.0;
    public static double kV2 = 0.004518;     // old kF 0.0003765 * 12
    public static double kP2 = 0.001;

    public static boolean VOLTAGE_COMP = true;   // false = divide feedforward by NOMINAL_VOLTAGE instead
    public static double NOMINAL_VOLTAGE = 12.0;
    public static double READY_TOL = 15;         // |error| below this (ticks/s) = AT SPEED
    public static boolean FEED_ONLY_AT_SPEED = false;   // true = feeding also waits for both wheels at speed

    // ==================== HOOD / ADJUST ====================
    public static double HOOD_POS = 0.285;
    public static double HOOD_STEP = 0.005;
    public static double HOOD_MIN = 0.0;
    public static double HOOD_MAX = 1.0;
    public static boolean HOOD2_MIRRORED = true;   // true: hood2 = 1 - pos + trim (servos face each other)
    public static double HOOD2_TRIM = 0.0;

    public static double ADJUST_POS = 0.7584;
    public static double ADJUST_STEP = 0.005;
    public static double ADJUST_MIN = 0.0;
    public static double ADJUST_MAX = 1.0;

    public static double SERVO_MOVE_S = 0.15;      // feeding waits this long after hood / adjust moves

    // ==================== FLAP / OTHER SERVOS ====================
    public static double FLAP_OPEN = 0.1;
    public static double FLAP_CLOSE = 0.7767;
    public static double SERVO2_POS = 0.0;         // held here the whole time
    public static double TURRET_POS = 0.900;       // held here the whole time (both turret servos)

    // ==================== INTAKE POWERS ====================
    // EXACT power sent to the intake motor (sign included). On this robot the intake pulls
    // pieces IN with NEGATIVE power. Another robot: flip the sign here or use INTAKE_REVERSED.
    public static double INTAKE_LOAD_POWER = -1.0;    // X: loading balls
    public static double INTAKE_SHOOT_POWER = -1.0;   // while firing (FEEDING step)
    public static double INTAKE_KICKBACK_POWER = 0.0; // during the kickback step

    // ==================== FEEDER POWERS ====================
    // EXACT power sent to the feeder motor (sign included). Positive = towards the shooter.
    public static double FEEDER_LOAD_POWER = 0.7;     // X: loading balls
    public static double FEEDER_SHOOT_POWER = 0.95;   // while firing (FEEDING step)
    public static double FEEDER_KICKBACK_POWER = -0.05; // kickback right after RB (backwards)

    // ==================== SHOT TIMING ====================
    public static double SHOOT_REVERSE_S = 0.1;      // kickback step lasts this long
    public static double SHOOT_FEED_DELAY_S = 0.3;   // feeding starts this long after RB (flap opening)
    public static double SHOOT_END_S = 3.0;          // shot ends + flap closes this long after RB (0 = never)

    // ==================== HARDWARE (own mapping) ====================
    private DcMotorEx shooter1, shooter2;
    private DcMotorEx intake, feeder;                       // may be null
    private Servo hood1, hood2, adjust, flap, servo2, turret1, turret2;   // may be null
    private VoltageSensor voltageSensor;

    private enum Shot { IDLE, KICKBACK, WAIT, FEEDING, PAUSED }

    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();

    private boolean flywheelOn = false;
    private boolean intakeOn = false;
    private boolean flapIsOpen = false;
    private Shot shot = Shot.IDLE;
    private double voltage = 12;
    private double feedHoldUntil = 0;   // seconds (now()); no shot feeding before this
    private double sentHood = Double.NaN, sentAdjust = Double.NaN;

    // previous button states (rising-edge detection)
    private boolean pA, pX, pRB, pLB, pBack, pUp, pDown, pLeft, pRight, pY, pB;

    // telemetry
    private double v1, v2, power1, power2;
    private double ff1, ff2, fb1, fb2;

    private static double now() {
        return System.nanoTime() / 1e9;
    }

    // ==================== INIT ====================

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // shooter motors - required
        shooter1 = hardwareMap.get(DcMotorEx.class, SHOOTER1_NAME);
        shooter2 = hardwareMap.get(DcMotorEx.class, SHOOTER2_NAME);
        setupShooter(shooter1, SHOOTER1_REVERSED);
        setupShooter(shooter2, SHOOTER2_REVERSED);

        // everything else - optional
        intake = optionalMotor(INTAKE_NAME, INTAKE_REVERSED);
        feeder = optionalMotor(FEEDER_NAME, FEEDER_REVERSED);
        hood1 = optionalServo(HOOD1_NAME);
        hood2 = optionalServo(HOOD2_NAME);
        adjust = optionalServo(ADJUST_NAME);
        flap = optionalServo(FLAP_NAME);
        servo2 = optionalServo(SERVO2_NAME);
        turret1 = optionalServo(TURRET1_NAME);
        turret2 = optionalServo(TURRET2_NAME);

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        voltage = voltageSensor.getVoltage();

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        telemetry.addLine("A flywheel | X intake | RB fire | LB flap | BACK abort");
        telemetry.addLine("dpad U/D hood | Y/B adjust | dpad R/L speed");
        telemetry.addData("missing (skipped)", missingDevices());
        telemetry.update();
    }

    private void setupShooter(DcMotorEx motor, boolean reversed) {
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // our controller, not the hub's
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // coast the flywheel
        motor.setPower(0);
    }

    private DcMotorEx optionalMotor(String name, boolean reversed) {
        if (name == null || name.isEmpty()) return null;
        DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);
        if (motor == null) return null;
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
        return motor;
    }

    private Servo optionalServo(String name) {
        if (name == null || name.isEmpty()) return null;
        return hardwareMap.tryGet(Servo.class, name);
    }

    private String missingDevices() {
        StringBuilder s = new StringBuilder();
        if (intake == null) s.append("intake ");
        if (feeder == null) s.append("feeder ");
        if (hood1 == null) s.append("hood1 ");
        if (hood2 == null) s.append("hood2 ");
        if (adjust == null) s.append("adjust ");
        if (flap == null) s.append("flap ");
        if (servo2 == null) s.append("servo2 ");
        if (turret1 == null) s.append("turret1 ");
        if (turret2 == null) s.append("turret2 ");
        return s.length() == 0 ? "none" : s.toString();
    }

    @Override
    public void start() {
        setFlap(false);
        if (servo2 != null) servo2.setPosition(SERVO2_POS);
        if (turret1 != null) turret1.setPosition(Range.clip(TURRET_POS, 0, 1));
        if (turret2 != null) turret2.setPosition(Range.clip(TURRET_POS, 0, 1));
        updateServos();
    }

    // ==================== LOOP ====================

    @Override
    public void loop() {
        buttons();
        updateServos();
        updateShot();
        runShooter();
        runIntake();
        showTelemetry();
    }

    @Override
    public void stop() {
        shooter1.setPower(0);
        shooter2.setPower(0);
        setIntakePowers(0, 0);
    }

    // ==================== BUTTONS ====================

    private void buttons() {
        boolean a = gamepad1.a, x = gamepad1.x, rb = gamepad1.right_bumper, back = gamepad1.back;
        boolean lb = gamepad1.left_bumper;
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        boolean y = gamepad1.y, b = gamepad1.b;

        if (a && !pA) flywheelOn = !flywheelOn;
        if (x && !pX) intakeOn = !intakeOn;
        if (rb && !pRB) startShot();
        if (back && !pBack) endShot();
        if (lb && !pLB) setFlap(!flapIsOpen);

        if (up && !pUp) HOOD_POS += HOOD_STEP;
        if (down && !pDown) HOOD_POS -= HOOD_STEP;
        if (y && !pY) ADJUST_POS += ADJUST_STEP;
        if (b && !pB) ADJUST_POS -= ADJUST_STEP;
        if (right && !pRight) TARGET_VELOCITY += VEL_STEP;
        if (left && !pLeft) TARGET_VELOCITY = Math.max(0, TARGET_VELOCITY - VEL_STEP);

        // keep the Dashboard values inside the servo limits
        HOOD_POS = Range.clip(HOOD_POS, HOOD_MIN, HOOD_MAX);
        ADJUST_POS = Range.clip(ADJUST_POS, ADJUST_MIN, ADJUST_MAX);

        pA = a; pX = x; pRB = rb; pLB = lb; pBack = back;
        pUp = up; pDown = down; pLeft = left; pRight = right; pY = y; pB = b;
    }

    // ==================== HOOD + ADJUST ====================

    // only writes a servo when its value changed (button OR Dashboard); every move holds the feed
    private void updateServos() {
        if (HOOD_POS != sentHood) {
            setHood(HOOD_POS);
            sentHood = HOOD_POS;
            holdFeed(SERVO_MOVE_S);
        }
        if (ADJUST_POS != sentAdjust) {
            if (adjust != null) adjust.setPosition(ADJUST_POS);
            sentAdjust = ADJUST_POS;
            holdFeed(SERVO_MOVE_S);
        }
    }

    /** hood1 gets the position; hood2 gets the mirror (1 - pos + trim) or the same position. */
    private void setHood(double position) {
        if (hood1 != null) hood1.setPosition(position);
        if (hood2 != null) {
            double p2 = HOOD2_MIRRORED ? 1 - position + HOOD2_TRIM : position + HOOD2_TRIM;
            hood2.setPosition(Range.clip(p2, 0, 1));
        }
    }

    private void holdFeed(double seconds) {
        feedHoldUntil = Math.max(feedHoldUntil, now() + seconds);
    }

    private boolean feedReady() {
        if (now() < feedHoldUntil) return false;
        if (FEED_ONLY_AT_SPEED && !atSpeed()) return false;
        return true;
    }

    // ==================== FLAP ====================

    private void setFlap(boolean open) {
        flapIsOpen = open;
        if (flap != null) flap.setPosition(open ? FLAP_OPEN : FLAP_CLOSE);
    }

    // ==================== SHOT ====================

    private void startShot() {
        intakeOn = false;
        setFlap(true);
        shotTimer.reset();
        shot = Shot.KICKBACK;
    }

    private void endShot() {
        shot = Shot.IDLE;
        setFlap(false);
    }

    private void updateShot() {
        if (shot == Shot.IDLE) return;
        double t = shotTimer.seconds();

        if (SHOOT_END_S > 0 && t >= SHOOT_END_S) {
            endShot();
            return;
        }
        switch (shot) {
            case KICKBACK:
                if (t >= SHOOT_REVERSE_S) shot = Shot.WAIT;
                break;
            case WAIT:      // flap opening
                if (t >= SHOOT_FEED_DELAY_S) shot = feedReady() ? Shot.FEEDING : Shot.PAUSED;
                break;
            case FEEDING:
                if (!feedReady()) shot = Shot.PAUSED;
                break;
            case PAUSED:    // hood / adjust moving (or not at speed)
                if (feedReady()) shot = Shot.FEEDING;
                break;
            default:
                break;
        }
    }

    // ==================== INTAKE / FEEDER ====================

    private void runIntake() {
        double intakePower = 0, feederPower = 0;   // WAIT / PAUSED / off = both stopped
        if (shot == Shot.KICKBACK) {
            intakePower = INTAKE_KICKBACK_POWER;
            feederPower = FEEDER_KICKBACK_POWER;
        } else if (shot == Shot.FEEDING) {
            intakePower = INTAKE_SHOOT_POWER;
            feederPower = FEEDER_SHOOT_POWER;
        } else if (shot == Shot.IDLE && intakeOn) {
            intakePower = INTAKE_LOAD_POWER;
            feederPower = FEEDER_LOAD_POWER;
        }
        setIntakePowers(intakePower, feederPower);
    }

    private void setIntakePowers(double intakePower, double feederPower) {
        if (intake != null) intake.setPower(intakePower);
        if (feeder != null) feeder.setPower(feederPower);
    }

    // ==================== SHOOTER kS / kV / kP ====================

    private void runShooter() {
        v1 = ENCODER1_REVERSED ? -shooter1.getVelocity() : shooter1.getVelocity();
        v2 = ENCODER2_REVERSED ? -shooter2.getVelocity() : shooter2.getVelocity();

        if (voltageTimer.milliseconds() >= 100) {   // voltage read is slow
            voltageTimer.reset();
            voltage = voltageSensor.getVoltage();
        }
        double volts = (VOLTAGE_COMP && voltage > 1) ? voltage : NOMINAL_VOLTAGE;

        if (flywheelOn && TARGET_VELOCITY > 0) {
            double target = TARGET_VELOCITY;
            ff1 = (kS1 * Math.signum(target) + kV1 * target) / volts;
            ff2 = (kS2 * Math.signum(target) + kV2 * target) / volts;
            fb1 = kP1 * (target - v1);
            fb2 = kP2 * (target - v2);
            power1 = Range.clip(ff1 + fb1, 0, 1);
            power2 = Range.clip(ff2 + fb2, 0, 1);
        } else {
            ff1 = ff2 = fb1 = fb2 = 0;
            power1 = power2 = 0;
        }
        shooter1.setPower(power1);
        shooter2.setPower(power2);
    }

    private double target() {
        return flywheelOn ? TARGET_VELOCITY : 0;
    }

    private boolean atSpeed() {
        return flywheelOn
                && Math.abs(TARGET_VELOCITY - v1) <= READY_TOL
                && Math.abs(TARGET_VELOCITY - v2) <= READY_TOL;
    }

    // ==================== TELEMETRY ====================

    private void showTelemetry() {
        telemetry.addData("flywheel", flywheelOn ? (atSpeed() ? "ON - AT SPEED" : "ON - spinning up") : "OFF");
        telemetry.addData("shot", shot);
        telemetry.addData("intake", intakeOn ? "ON" : "OFF");
        telemetry.addData("flap", flapIsOpen ? "OPEN" : "CLOSED");

        // numeric lines -> graphable on Dashboard
        telemetry.addData("target", target());
        telemetry.addData("v1", v1);
        telemetry.addData("v2", v2);
        telemetry.addData("error1", target() - v1);
        telemetry.addData("error2", target() - v2);
        telemetry.addData("power1", power1);
        telemetry.addData("power2", power2);
        telemetry.addData("ff1", ff1);
        telemetry.addData("fb1", fb1);
        telemetry.addData("ff2", ff2);
        telemetry.addData("fb2", fb2);
        telemetry.addData("voltage", voltage);
        telemetry.addData("intakePower", intake != null ? intake.getPower() : 0);
        telemetry.addData("feederPower", feeder != null ? feeder.getPower() : 0);

        telemetry.addData("hood", "%.4f", HOOD_POS);
        telemetry.addData("adjust", "%.4f", ADJUST_POS);
        telemetry.addData("feed hold", now() < feedHoldUntil ? "HOLD (servo moving)" : "ready");
        telemetry.update();
    }
}
