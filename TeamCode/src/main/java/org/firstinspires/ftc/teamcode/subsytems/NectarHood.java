package org.firstinspires.ftc.teamcode.subsytems;

import static com.pedropathing.ivy.commands.Commands.instant;

import android.service.controls.actions.CommandAction;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class NectarHood {
    private final Servo pollenHood;
    double angle;
    double ticksPerDegree = 1.0/360.0;
    double verticalVel = 4.71; // m/s
    double initalOffset = .4; //placeholder

    public NectarHood(HardwareMap hardwareMap) {
        pollenHood = hardwareMap.get(Servo.class, "Nectar Hood");
    }

    public void AdjustHood(double robotX, double robotY, double flywheelSpeed) {

        angle = Math.asin(verticalVel/flywheelSpeed);

        pollenHood.setPosition(angle*ticksPerDegree - initalOffset);
    }

    public Command adjustHood (double robotX, double robotY, double flywheelSpeed) {
        return instant(() -> AdjustHood(robotX, robotY, flywheelSpeed));
    }
}
