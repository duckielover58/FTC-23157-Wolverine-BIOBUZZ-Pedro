package org.firstinspires.ftc.teamcode.subsytems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.subsytems.globalConstants.*;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class PollenHood {
    private final Servo pollenHood;
    double angle;

    private boolean otherBlueHive;
    private boolean otherRedHive;

    double verticalVel; // m/s
    double horizontalVel;

    public PollenHood(HardwareMap hardwareMap) {
        pollenHood = hardwareMap.get(Servo.class, "Pollen Hood");
    }

    public void AdjustHoodBlue(double robotX, double robotY, double flywheelSpeed) {
        boolean second = (robotY > 72) != otherBlueHive;
        double blueX = second ? BLUE_2_X : BLUE_1_X;
        double blueY = second ? BLUE_2_Y : BLUE_1_Y;

        double distInches = Math.hypot(blueX - robotX, blueY - robotY);
        double distMeters = distInches * 0.0254;

        horizontalVel = distMeters / TIME;
        verticalVel = Math.sqrt(2.0 * 9.81 * (VERT_TARGET - LAUNCH_HEIGHT));

        angle = Math.toDegrees(Math.atan2(verticalVel, horizontalVel));

        pollenHood.setPosition(HOOD_INITIAL_OFFSET + angle * HOOD_TICKS_PER_DEGREE);
    }

    public void AdjustHoodRed(double robotX, double robotY, double flywheelSpeed) {
        boolean second = (robotY > 72) != otherRedHive;
        double redX = second ? RED_2_X : RED_1_X;
        double redY = second ? RED_2_Y : RED_1_Y;

        double distInches = Math.hypot(redX - robotX, redY - robotY);
        double distMeters = distInches * 0.0254;

        horizontalVel = distMeters / TIME;
        verticalVel = Math.sqrt(2.0 * 9.81 * (VERT_TARGET - LAUNCH_HEIGHT));

        angle = Math.toDegrees(Math.atan2(verticalVel, horizontalVel));

        pollenHood.setPosition(HOOD_INITIAL_OFFSET + angle * HOOD_TICKS_PER_DEGREE);
    }

    public void AdjustHood(double robotX, double robotY, double flywheelSpeed) {
        AdjustHoodBlue(robotX, robotY, flywheelSpeed);
    }

    public void SwitchBlue() {
        otherBlueHive = !otherBlueHive;
    }

    public void SwitchRed() {
        otherRedHive = !otherRedHive;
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
