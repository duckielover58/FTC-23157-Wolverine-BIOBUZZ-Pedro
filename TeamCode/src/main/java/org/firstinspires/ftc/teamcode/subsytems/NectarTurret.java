package org.firstinspires.ftc.teamcode.subsytems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.subsytems.globalConstants.*;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class NectarTurret {

    private final Servo nectarTurret;

    double blueX = BLUE_1_X;
    double blueY = BLUE_1_Y;
    double redX = RED_1_X;
    double redY = RED_1_Y;

    public NectarTurret (HardwareMap hardwareMap) {nectarTurret = hardwareMap.get(Servo.class, "nectarTurret");}

    public void targetPosition(double targetAngle) {
        nectarTurret.setPosition((targetAngle * TURRET_TICKS_PER_DEGREE));
    }

    public void TrackBlue(double robotX, double robotY, double robotHeading) {
        if (robotY > 72.0) {
            blueX = BLUE_2_X;
            blueY = BLUE_2_Y;
        } else {
            blueX = BLUE_1_X;
            blueY = BLUE_1_Y;
        }

        double targetAngle = Math.toDegrees(Math.atan2(blueX - robotY, blueY - robotX));
        double turretRelRobo = robotHeading + (nectarTurret.getPosition() * TURRET_DEGREES_PER_TICK);

        double approachAngle = -(turretRelRobo - targetAngle);

        if (approachAngle > 180) {
            approachAngle -= 360;
        } else if (approachAngle < -180) {
            approachAngle += 360;
        }

        targetPosition(approachAngle);
    }

    public void TrackRed(double robotX, double robotY, double robotHeading) {
        if (robotY > 72.0) {
            redX = RED_2_X;
            redY = RED_2_Y;
        } else {
            redX = RED_1_X;
            redY = RED_1_Y;
        }

        double targetAngle = Math.toDegrees(Math.atan2(redX - robotY, redY - robotX));
        double turretRelRobo = robotHeading + (nectarTurret.getPosition() * TURRET_DEGREES_PER_TICK);

        double approachAngle = -(turretRelRobo - targetAngle);

        if (approachAngle > 180) {
            approachAngle -= 360;
        } else if (approachAngle < -180) {
            approachAngle += 360;
        }

        targetPosition(approachAngle);
    }

    public void SwitchBlue() {
        blueX = BLUE_2_X;
        blueY = BLUE_2_Y;
    }

    public void SwitchRed() {
        redX = RED_2_X;
        redY = RED_2_Y;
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
