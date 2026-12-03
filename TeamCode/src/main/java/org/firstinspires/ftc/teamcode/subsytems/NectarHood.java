package org.firstinspires.ftc.teamcode.subsytems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.subsytems.globalConstants.*;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class NectarHood {
    private final Servo nectarHood;
    double angle;

    double blueX = BLUE_1_X;
    double blueY = BLUE_1_Y;
    double redX = RED_1_X;
    double redY = RED_1_Y;

    double verticalVel; // m/s
    double horizontalVel;

    public NectarHood(HardwareMap hardwareMap) {
        nectarHood = hardwareMap.get(Servo.class, "Nectar Hood");
    }

    public void AdjustHoodBlue(double robotX, double robotY, double flywheelSpeed) {
        if (robotY > 72.0) {
            blueX = BLUE_2_X;
            blueY = BLUE_2_Y;
        } else {
            blueX = BLUE_1_X;
            blueY = BLUE_1_Y;
        }

        double distInches = Math.hypot(blueX - robotX, blueY - robotY);
        double distMeters = distInches * 0.0254;

        horizontalVel = distMeters / TIME;
        verticalVel = Math.sqrt(2.0 * 9.81 * (VERT_TARGET - LAUNCH_HEIGHT));

        angle = Math.toDegrees(Math.atan2(verticalVel, horizontalVel));

        nectarHood.setPosition(angle * HOOD_TICKS_PER_DEGREE - HOOD_INITIAL_OFFSET);
    }

    public void AdjustHoodRed(double robotX, double robotY, double flywheelSpeed) {
        if (robotY > 72.0) {
            redX = RED_2_X;
            redY = RED_2_Y;
        } else {
            redX = RED_1_X;
            redY = RED_1_Y;
        }

        double distInches = Math.hypot(redX - robotX, redY - robotY);
        double distMeters = distInches * 0.0254;

        horizontalVel = distMeters / TIME;
        verticalVel = Math.sqrt(2.0 * 9.81 * (VERT_TARGET - LAUNCH_HEIGHT));

        angle = Math.toDegrees(Math.atan2(verticalVel, horizontalVel));

        nectarHood.setPosition(angle * HOOD_TICKS_PER_DEGREE - HOOD_INITIAL_OFFSET);
    }

    public void AdjustHood(double robotX, double robotY, double flywheelSpeed) {
        AdjustHoodBlue(robotX, robotY, flywheelSpeed);
    }

    public void SwitchBlue() {
        blueX = BLUE_2_X;
        blueY = BLUE_2_Y;
    }

    public void SwitchRed() {
        redX = RED_2_X;
        redY = RED_2_Y;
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
