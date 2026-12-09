package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Configurable
public class Shooter {

    public static volatile double SHOOTER_RPM = 3800.0;
    public static volatile double RPM_TOLERANCE = 150.0;
    public static volatile double MOTOR_TICKS_PER_REV = 28.0;

    public static volatile double FEEDER_RETRACTED_POSITION = 0.510;
    public static volatile double FEEDER_EXTENDED_POSITION = 0.950;

    // Timing for Ivy autonomous shoot sequence
    public static volatile long SPIN_UP_TIMEOUT_MS = 2000;
    public static volatile long FEED_HOLD_MS = 350;

    private final DcMotorEx pollFly;
    private final Servo feeder;

    private boolean flywheelEnabled = false;
    private boolean feederExtended = false;

    public Shooter(HardwareMap hardwareMap) {
        pollFly = hardwareMap.get(DcMotorEx.class, "pollFly");
        feeder = hardwareMap.get(Servo.class, "feeder");

        pollFly.setDirection(DcMotorEx.Direction.REVERSE);
        retractFeeder();
    }

    /** Call once per loop so live Panels RPM/encoder edits apply immediately while spinning. */
    public void update() {
        if (flywheelEnabled) {
            setFlywheelRpm(SHOOTER_RPM);
        }
    }

    public void spinUp() {
        flywheelEnabled = true;
        setFlywheelRpm(SHOOTER_RPM);
    }

    public void stopFlywheel() {
        flywheelEnabled = false;
        setFlywheelRpm(0.0);
    }

    public void toggleFlywheel() {
        if (flywheelEnabled) {
            stopFlywheel();
        } else {
            spinUp();
        }
    }

    public boolean isFlywheelEnabled() {
        return flywheelEnabled;
    }

    public double getCurrentRpm() {
        return (pollFly.getVelocity() * 60.0) / MOTOR_TICKS_PER_REV;
    }

    public boolean isAtTargetRpm() {
        return flywheelEnabled && Math.abs(getCurrentRpm() - SHOOTER_RPM) <= RPM_TOLERANCE;
    }

    public void extendFeeder() {
        feederExtended = true;
        feeder.setPosition(FEEDER_EXTENDED_POSITION);
    }

    public void retractFeeder() {
        feederExtended = false;
        feeder.setPosition(FEEDER_RETRACTED_POSITION);
    }

    public void toggleFeeder() {
        if (feederExtended) {
            retractFeeder();
        } else {
            extendFeeder();
        }
    }

    public double getFeederPosition() {
        return feeder.getPosition();
    }

    private void setFlywheelRpm(double rpm) {
        double ticksPerSec = (rpm * MOTOR_TICKS_PER_REV) / 60.0;
        pollFly.setVelocity(ticksPerSec);
    }

    // --- Ivy Command Factories ---

    public Command spinUpCommand() {
        return instant(this::spinUp).requiring(this);
    }

    public Command stopCommand() {
        return instant(() -> {
            retractFeeder();
            stopFlywheel();
        }).requiring(this);
    }

    /**
     * Revs up pollFly, waits until it reaches target RPM (or times out),
     * extends the feeder to fire, then retracts the feeder.
     * Leaves the flywheel spinning if you want rapid follow-up shots;
     * chain with stopCommand() when finished shooting.
     */
    public Command shootCommand() {
        return sequential(
            instant(this::spinUp),
            race(
                waitUntil(this::isAtTargetRpm),
                waitMs(SPIN_UP_TIMEOUT_MS)
            ),
            instant(this::extendFeeder),
            waitMs(FEED_HOLD_MS),
            instant(this::retractFeeder)
        ).requiring(this);
    }
}