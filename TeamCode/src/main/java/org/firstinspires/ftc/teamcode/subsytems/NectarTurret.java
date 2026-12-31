package org.firstinspires.ftc.teamcode.subsytems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.subsytems.globalConstants.*;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class NectarTurret {

    private final Servo nectarTurret;

    private boolean otherBlueHive;
    private boolean otherRedHive;

    public NectarTurret (HardwareMap hardwareMap) {nectarTurret = hardwareMap.get(Servo.class, "nectarTurret");}

    public void targetPosition(double targetAngle) {
        nectarTurret.setPosition((targetAngle * TURRET_TICKS_PER_DEGREE));
    }

    // Pose.heading() is in radians. The servo takes an absolute angle relative to the robot.
    private void aim(double dx, double dy, double heading) {
        double angle = Math.toDegrees(Math.atan2(dy, dx) - heading);
        targetPosition((angle % 360 + 360) % 360);
    }

    public void TrackBlue(double robotX, double robotY, double robotHeading) {
        boolean second = (robotY > 72) != otherBlueHive;
        double blueX = second ? BLUE_2_X : BLUE_1_X;
        double blueY = second ? BLUE_2_Y : BLUE_1_Y;
        aim(blueX - robotX, blueY - robotY, robotHeading);
    }

    public void TrackRed(double robotX, double robotY, double robotHeading) {
        boolean second = (robotY > 72) != otherRedHive;
        double redX = second ? RED_2_X : RED_1_X;
        double redY = second ? RED_2_Y : RED_1_Y;
        aim(redX - robotX, redY - robotY, robotHeading);
    }

    public void SwitchBlue() {
        otherBlueHive = !otherBlueHive;
    }

    public void SwitchRed() {
        otherRedHive = !otherRedHive;
    }

    // Command taking fixed coordinates when built
    public Command trackBlue(double robotX, double robotY, double robotHeading) {
        return instant(() -> TrackBlue(robotX, robotY, robotHeading));
    }

    public Command trackRed(double robotX, double robotY, double robotHeading) {
        return instant(() -> TrackRed(robotX, robotY, robotHeading));
    }

    public Command switchBlue() {
        return instant(this::SwitchBlue);
    }

    public Command switchRed() {
        return instant(this::SwitchRed);
    }
}
