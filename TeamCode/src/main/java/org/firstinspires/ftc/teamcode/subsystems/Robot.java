package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

public class Robot {

    public final Follower follower;
    public final Intake intake;
    public final Shooter shooter;

    public Robot(HardwareMap hardwareMap) {
        // Use your Pedro Constants factory method here
        this.follower = Constants.create(hardwareMap);
        this.intake = new Intake(hardwareMap);
        this.shooter = new Shooter(hardwareMap);
    }

    /** Call once per loop in both TeleOp and Auto. */
    public void update() {
        follower.update();
        shooter.update();
    }
}