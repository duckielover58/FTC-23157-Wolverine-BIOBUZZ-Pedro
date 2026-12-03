package org.firstinspires.ftc.teamcode.subsytems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class PollenTurret {

    private final Servo pollenTurret;
    double ticks = 415;
    double degreesPerTick = 360.0;
    double ticksPerDegree = 1.0/degreesPerTick;
    double blue1X = 84.0;
    double blue1Y = 55.0;
    double blue2X = 84.0;
    double blue2Y = 84.0;
    double red1X = 57.0;
    double red1Y = 57.0;
    double red2X = 57.0;
    double red2Y = 88.0;

    double blueX = blue1X;
    double blueY = blue1Y;
    double redX = red1X;
    double redY = red1Y;

    public PollenTurret (HardwareMap hardwareMap) {pollenTurret = hardwareMap.get(Servo.class, "pollenTurret");}

    public void targetPosition(double targetAngle) {
        pollenTurret.setPosition((targetAngle * ticksPerDegree));
    }

    public void TrackBlue(double robotX, double robotY, double robotHeading) {
        if (robotY > 72.0) {
            blueX = blue2X;
            blueY = blue2Y;
        } else {
            blueX = blue1X;
            blueY = blue1Y;
        }

        double targetAngle = Math.toDegrees(Math.atan2(blueX - robotY, blueY - robotX));
        double turretRelRobo = robotHeading + (pollenTurret.getPosition() * degreesPerTick);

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
            redX = red2X;
            redY = red2Y;
        } else {
            redX = red1X;
            redY = red1Y;
        }

        double targetAngle = Math.toDegrees(Math.atan2(redX - robotY, redY - robotX));
        double turretRelRobo = robotHeading + (pollenTurret.getPosition() * degreesPerTick);

        double approachAngle = -(turretRelRobo - targetAngle);

        if (approachAngle > 180) {
            approachAngle -= 360;
        } else if (approachAngle < -180) {
            approachAngle += 360;
        }

        targetPosition(approachAngle);
    }

    public void SwitchBlue() {
        blueX = blue2X;
        blueY = blue2Y;
    }

    public void SwitchRed() {
        redX = red2X;
        redY = red2Y;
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
