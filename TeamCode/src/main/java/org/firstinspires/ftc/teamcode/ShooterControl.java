package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.Arrays;

/**
 * Distance-based, battery-voltage-independent speed control for a TWO-motor shooter
 * ("shooterBottom" + "shooterTop", both goBILDA 5000-series bare motors with encoders).
 *
 * Each motor runs its own speed loop on its own encoder, with the same gains. That works whether the
 * two motors drive one shared flywheel or separate top/bottom wheels. TOP_RPM_SCALE lets the top wheel
 * run at a different speed than the bottom one (e.g. for spin); 1.0 = same speed.
 *
 * 1. Distance -> target RPM: a lookup table (DIST_n, RPM_n) that you fill in experimentally with the
 *    ShooterTuning OpMode. Between table points the RPM is linearly interpolated; outside the table
 *    it uses the nearest end point.
 *
 * 2. Speed control per motor, two options (USE_BANG_BANG):
 *    - Bang-bang (WPILib style): full power when below target, otherwise BANG_BANG_FF_SCALE * feedforward.
 *    - PIDF: power = (kS + kV*target + kP*error + kI*integral(error)) * (NOMINAL_VOLTAGE / batteryVoltage)
 *    Both measure real speed with the encoders and scale feedforward by battery voltage, so they hold the
 *    same RPM on a full or a tired battery.
 *
 * All public static fields are editable live in FTC Dashboard under "ShooterControl".
 */
@Config
public class ShooterControl {

    // ===================== MOTORS =====================
    /** goBILDA 5000 series bare motor (1:1): 28 encoder ticks per motor rev. */
    public static double MOTOR_TICKS_PER_REV = 28;
    /** Highest RPM a target may ask for. Set to what the shooter actually reaches at full power. */
    public static double MOTOR_FREE_RPM = 5800;
    /** Flip a motor if it spins the wrong way (read at INIT only). Matches Tele: bottom REVERSE, top FORWARD. */
    public static boolean BOTTOM_REVERSED = true;
    public static boolean TOP_REVERSED = false;
    /** Top motor target = bottom target * this. 1.0 = same speed. */
    public static double TOP_RPM_SCALE = 1.0;

    // ===================== CONTROLLER =====================
    /**
     * true  = bang-bang (WPILib-style): full power when below target, otherwise
     *         BANG_BANG_FF_SCALE * feedforward. Simple, recovers fastest after a shot, barely needs tuning.
     * false = PIDF (kS/kV/kP/kI below).
     */
    public static boolean USE_BANG_BANG = true;
    /**
     * Fraction of the feedforward (kS + kV*target, voltage-compensated) applied when at/above target.
     * WPILib recommends ~0.9 so feedforward alone slightly undershoots and bang-bang tops it up.
     * 0 = pure bang-bang (full power / zero power). Works even if kV is off, just wobbles more.
     */
    public static double BANG_BANG_FF_SCALE = 0.9;
    /** Voltage the feedforward gains are expressed at. */
    public static double NOMINAL_VOLTAGE = 12.0;
    /** Power (at NOMINAL_VOLTAGE) per RPM. Start at 1/free-speed; refine with START in ShooterTuning. */
    public static double kV = 0.0002653;
    /** Power (at NOMINAL_VOLTAGE) needed to overcome friction once spinning. */
    public static double kS = 0.0;
    /** Power per RPM of error. 0.0005 -> 200 RPM low adds 0.1 power. */
    public static double kP = 0.0005;
    /** Power per (RPM * second) of accumulated error. Removes steady-state undershoot. */
    public static double kI = 0.0002;
    /** Only integrate when within this many RPM of target. */
    public static double I_ZONE_RPM = 3000;
    /** Max power the integral term may contribute (at NOMINAL_VOLTAGE). */
    public static double I_MAX_POWER = 0.6;
    /** Low-pass on measured velocity, 0 = raw, 0.9 = very smooth but laggy. */
    public static double VELOCITY_FILTER = 0.3;
    /** Within this many RPM of target (both motors) = ready to shoot. */
    public static double RPM_TOLERANCE = 75;
    /** How often to re-read battery voltage (reading it every loop slows the loop down). */
    public static double VOLTAGE_READ_INTERVAL_MS = 250;

    // ===================== DISTANCE -> RPM TABLE =====================
    // Distance from turret pivot to hive (inches) -> bottom motor RPM (top = this * TOP_RPM_SCALE).
    // TODO: fill in with ShooterTuning. Points can be in any order; set a pair to 0/0 to ignore it.
    public static double DIST_1 = 0, RPM_1 = 0;
    public static double DIST_2 = 41.6, RPM_2 = 2800;
    public static double DIST_3 = 50, RPM_3 = 3000;
    public static double DIST_4 = 57, RPM_4 = 3050;
    public static double DIST_5 = 72, RPM_5 = 3250;
    public static double DIST_6 = 0, RPM_6 = 0;

    // =====================================================
//000.2653
    /** One motor + its own speed loop. */
    public static class Wheel {
        private final DcMotorEx motor;
        private double targetRpm = 0;
        private double rawRpm = 0;
        private double measuredRpm = 0;
        private double integralPower = 0;
        private double lastPower = 0;
        private long fullPowerSinceMs = 0;

        Wheel(HardwareMap hardwareMap, String name, boolean reversed) {
            motor = hardwareMap.get(DcMotorEx.class, name);
            motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            // FLOAT, not BRAKE: an unpowered motor in BRAKE fights the other motor / the spinning wheel.
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // we run our own velocity loop
        }

        void read() {
            rawRpm = motor.getVelocity() / MOTOR_TICKS_PER_REV * 60.0;
            measuredRpm = VELOCITY_FILTER * measuredRpm + (1 - VELOCITY_FILTER) * rawRpm;
        }

        void control(double target, double voltageScale, double dt) {
            targetRpm = target;
            if (USE_BANG_BANG) {
                integralPower = 0;
                // Decide on the unfiltered speed: filtering adds lag, which makes bang-bang overshoot.
                double ff = (kS + kV * target) * voltageScale * BANG_BANG_FF_SCALE;
                apply(rawRpm < target ? 1.0 : ff);
                return;
            }
            double error = target - measuredRpm;
            if (Math.abs(error) < I_ZONE_RPM) {
                integralPower += kI * error * dt;
                integralPower = Math.max(-I_MAX_POWER, Math.min(I_MAX_POWER, integralPower));
            }
            double power = (kS + kV * target + kP * error + integralPower) * voltageScale;
            // Anti-windup: if we're already maxed out, don't let the integral keep growing.
            if (power >= 1 && error > 0) integralPower -= kI * error * dt;
            apply(power);
        }

        void apply(double power) {
            power = Math.max(0, Math.min(1, power)); // flywheel: never drive backwards, just coast
            if (power >= 0.99) {
                if (fullPowerSinceMs == 0) fullPowerSinceMs = System.currentTimeMillis();
            } else {
                fullPowerSinceMs = 0;
            }
            motor.setPower(power);
            lastPower = power;
        }

        void off() {
            targetRpm = 0;
            integralPower = 0;
            apply(0);
        }

        /** kV that would make feedforward alone hold this motor's current speed. */
        double suggestedKV(double voltage) {
            if (measuredRpm < 500) return Double.NaN;
            return (lastPower * voltage / NOMINAL_VOLTAGE - kS) / measuredRpm;
        }

        boolean saturated() {
            return lastPower >= 0.99 && targetRpm - measuredRpm > RPM_TOLERANCE
                    && fullPowerSinceMs > 0 && System.currentTimeMillis() - fullPowerSinceMs > 1500;
        }

        boolean atTarget() { return targetRpm > 0 && Math.abs(targetRpm - measuredRpm) < RPM_TOLERANCE; }

        public double getTargetRpm() { return targetRpm; }
        public double getMeasuredRpm() { return measuredRpm; }
        public double getError() { return targetRpm - measuredRpm; }
        public double getLastPower() { return lastPower; }
        public double getIntegralPower() { return integralPower; }
    }

    public final Wheel bottom;
    public final Wheel top;
    private final VoltageSensor voltageSensor;

    private boolean enabled = false;
    private double targetRpm = 0;   // bottom target; top = targetRpm * TOP_RPM_SCALE
    private double voltage = NOMINAL_VOLTAGE;
    private long lastVoltageReadMs = 0;
    private long lastUpdateNanos = 0;
    private double openLoopPower = Double.NaN; // NaN = closed loop (normal)

    public ShooterControl(HardwareMap hardwareMap) {
        this(hardwareMap, "shooterBottom", "shooterTop");
    }

    public ShooterControl(HardwareMap hardwareMap, String bottomName, String topName) {
        bottom = new Wheel(hardwareMap, bottomName, BOTTOM_REVERSED);
        top = new Wheel(hardwareMap, topName, TOP_REVERSED);

        VoltageSensor found = null;
        for (VoltageSensor vs : hardwareMap.voltageSensor) {
            if (vs.getVoltage() > 0) { found = vs; break; }
        }
        voltageSensor = found;
        readVoltage();
    }

    /** Target RPM for a given distance (inches), interpolated from the table. */
    public static double rpmForDistance(double distance) {
        double[][] pts = {
                {DIST_1, RPM_1}, {DIST_2, RPM_2}, {DIST_3, RPM_3},
                {DIST_4, RPM_4}, {DIST_5, RPM_5}, {DIST_6, RPM_6}
        };
        // Drop unused (0/0) points and sort by distance.
        double[][] table = Arrays.stream(pts)
                .filter(p -> p[0] > 0 && p[1] > 0)
                .sorted((a, b) -> Double.compare(a[0], b[0]))
                .toArray(double[][]::new);
        if (table.length == 0) return 0;
        if (distance <= table[0][0]) return table[0][1];
        if (distance >= table[table.length - 1][0]) return table[table.length - 1][1];
        for (int i = 0; i < table.length - 1; i++) {
            double d0 = table[i][0], d1 = table[i + 1][0];
            if (distance <= d1) {
                double t = (distance - d0) / (d1 - d0);
                return table[i][1] + t * (table[i + 1][1] - table[i][1]);
            }
        }
        return table[table.length - 1][1];
    }

    /** Aim the flywheel speed at whatever the table says for this distance. Call every loop, then update(). */
    public void setTargetFromDistance(double distance) {
        targetRpm = rpmForDistance(distance);
    }

    /** Set an exact (bottom) RPM, used for manual tuning. */
    public void setTargetRpm(double rpm) {
        targetRpm = Math.max(0, rpm);
    }

    /** Run both control loops. Call once per loop (after clearing the bulk cache). */
    public void update() {
        bottom.read();
        top.read();

        if (System.currentTimeMillis() - lastVoltageReadMs >= VOLTAGE_READ_INTERVAL_MS) readVoltage();

        long nowNanos = System.nanoTime();
        double dt = lastUpdateNanos == 0 ? 0 : (nowNanos - lastUpdateNanos) / 1e9;
        lastUpdateNanos = nowNanos;
        dt = Math.min(dt, 0.1); // ignore long pauses

        double bottomTarget = Math.min(targetRpm, MOTOR_FREE_RPM);
        double topTarget = Math.min(targetRpm * TOP_RPM_SCALE, MOTOR_FREE_RPM);

        if (!enabled || bottomTarget <= 0) {
            bottom.off();
            top.off();
            return;
        }

        // Diagnostic: raw power to both, no speed control (see ShooterTuning OPEN LOOP mode).
        if (!Double.isNaN(openLoopPower)) {
            bottom.targetRpm = bottomTarget;
            top.targetRpm = topTarget;
            bottom.integralPower = 0;
            top.integralPower = 0;
            bottom.apply(openLoopPower);
            top.apply(openLoopPower);
            return;
        }

        double voltageScale = NOMINAL_VOLTAGE / voltage;
        bottom.control(bottomTarget, voltageScale, dt);
        top.control(topTarget, voltageScale, dt);
    }

    private void readVoltage() {
        lastVoltageReadMs = System.currentTimeMillis();
        if (voltageSensor == null) return;
        double v = voltageSensor.getVoltage();
        if (v > 6) voltage = v; // ignore glitch readings
    }

    /** Average of both motors' suggested kV (kV is shared). */
    public double getSuggestedKV() {
        double b = bottom.suggestedKV(voltage), t = top.suggestedKV(voltage);
        if (Double.isNaN(b)) return t;
        if (Double.isNaN(t)) return b;
        return (b + t) / 2;
    }

    /**
     * Copy the suggested kV into kV (while spinning steadily). Integral terms are reset because the
     * feedforward now supplies what they were making up for.
     * @return true if applied
     */
    public boolean applySuggestedKV() {
        double suggested = getSuggestedKV();
        if (Double.isNaN(suggested) || suggested <= 0 || isSaturated()) return false;
        kV = suggested;
        bottom.integralPower = 0;
        top.integralPower = 0;
        return true;
    }

    /** Both motors within RPM_TOLERANCE of their targets. */
    public boolean isReady() {
        return enabled && targetRpm > 0 && bottom.atTarget() && top.atTarget();
    }

    /** Either motor at full power for >1.5 s and still below target: it physically can't go faster. */
    public boolean isSaturated() {
        return enabled && (bottom.saturated() || top.saturated());
    }

    public void setEnabled(boolean enabled) { this.enabled = enabled; }
    public boolean isEnabled() { return enabled; }
    /** Bottom target RPM (top = this * TOP_RPM_SCALE). */
    public double getTargetRpm() { return targetRpm; }
    /** Average measured RPM of both motors. */
    public double getMeasuredRpm() { return (bottom.measuredRpm + top.measuredRpm) / 2; }
    public double getVoltage() { return voltage; }
    /** Diagnostic: drive both with this raw power (0..1) instead of speed control. NaN = back to normal. */
    public void setOpenLoopPower(double power) { openLoopPower = power; }

    public void stop() {
        enabled = false;
        bottom.off();
        top.off();
    }
}
