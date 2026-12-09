package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Configurable
public class Intake {

    public static volatile double INTAKE_POWER = 1.0;

    private final DcMotor intake;

    public Intake(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, "intake");
        // Uncomment if forward/reverse are flipped:
        intake.setDirection(DcMotor.Direction.REVERSE);
    }

    public void setPower(double power) {
        intake.setPower(power);
    }

    public void runForward() {
        setPower(INTAKE_POWER);
    }

    public void runReverse() {
        setPower(-INTAKE_POWER);
    }

    public void stop() {
        setPower(0.0);
    }

    // --- Ivy Command Factories ---

    public Command intakeCommand() {
        return instant(this::runForward).requiring(this);
    }

    public Command reverseCommand() {
        return instant(this::runReverse).requiring(this);
    }

    public Command stopCommand() {
        return instant(this::stop).requiring(this);
    }
}