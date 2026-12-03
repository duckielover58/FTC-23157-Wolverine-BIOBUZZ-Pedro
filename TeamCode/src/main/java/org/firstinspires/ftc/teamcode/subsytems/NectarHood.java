package org.firstinspires.ftc.teamcode.subsytems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class NectarHood {
    private final Servo nectarHood;
    double angle;
    double ticksPerDegree = 1.0/360.0;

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

    double vertTarget = 1.5;
    double launchHeight = .393;

    double verticalVel; // m/s
    double horizontalVel;
    double time = 0.48;
    double initalOffset = .4; //placeholder

    public NectarHood(HardwareMap hardwareMap) {
        nectarHood = hardwareMap.get(Servo.class, "Nectar Hood");
    }

    public void AdjustHoodBlue(double robotX, double robotY, double flywheelSpeed) {
        if (robotY > 72.0) {
            blueX = blue2X;
            blueY = blue2Y;
        } else {
            blueX = blue1X;
            blueY = blue1Y;
        }

        double distInches = Math.hypot(blueX - robotX, blueY - robotY);
        double distMeters = distInches * 0.0254;

        horizontalVel = distMeters / time;
        verticalVel = Math.sqrt(2.0 * 9.81 * (vertTarget - launchHeight));

        angle = Math.toDegrees(Math.atan2(verticalVel, horizontalVel));

        nectarHood.setPosition(angle * ticksPerDegree - initalOffset);
    }

    public void AdjustHoodRed(double robotX, double robotY, double flywheelSpeed) {
        if (robotY > 72.0) {
            redX = red2X;
            redY = red2Y;
        } else {
            redX = red1X;
            redY = red1Y;
        }

        double distInches = Math.hypot(redX - robotX, redY - robotY);
        double distMeters = distInches * 0.0254;

        horizontalVel = distMeters / time;
        verticalVel = Math.sqrt(2.0 * 9.81 * (vertTarget - launchHeight));

        angle = Math.toDegrees(Math.atan2(verticalVel, horizontalVel));

        nectarHood.setPosition(angle * ticksPerDegree - initalOffset);
    }

    public void AdjustHood(double robotX, double robotY, double flywheelSpeed) {
        AdjustHoodBlue(robotX, robotY, flywheelSpeed);
    }

    public void SwitchBlue() {
        blueX = blue2X;
        blueY = blue2Y;
    }

    public void SwitchRed() {
        redX = red2X;
        redY = red2Y;
    }

    public Command adjustHoodBlue(double robotX, double robotY, double flywheelSpeed) {
        return instant(() -> AdjustHoodBlue(robotX, robotY, flywheelSpeed));
    }

    public Command adjustHoodRed(double robotX, double robotY, double flywheelSpeed) {
        return instant(() -> AdjustHoodRed(robotX, robotY, flywheelSpeed));
    }

    public Command adjustHood(double robotX, double robotY, double flywheelSpeed) {
        return instant(() -> AdjustHood(robotX, robotY, flywheelSpeed));
    }

    public Command switchBlue() {
        return instant(this::SwitchBlue);
    }

    public Command switchRed() {
        return instant(this::SwitchRed);
    }
}
