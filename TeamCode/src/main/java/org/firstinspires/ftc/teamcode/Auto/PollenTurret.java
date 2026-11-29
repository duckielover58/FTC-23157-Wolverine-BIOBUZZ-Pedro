package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class PollenTurret {

    private final Servo pollenTurret;
    double ticks = 415;
    double degreesPerTick = 360.0;
    double ticksPerDegree = 1.0/degreesPerTick;

    public PollenTurret (HardwareMap hardwareMap) {pollenTurret = hardwareMap.get(Servo.class, "pollenTurret");}

    public void targetPosition(double targetAngle) {
        pollenTurret.setPosition((targetAngle * ticksPerDegree));
    }

    public void TrackBlue(double robotX, double robotY, double robotHeading) {
        double targetAngle = Math.toDegrees(Math.atan2(72.0 - robotY, 72.0 - robotX));
        double turretRelRobo = robotHeading + (pollenTurret.getPosition() * degreesPerTick);

        double approachAngle = -(turretRelRobo - targetAngle);

        if (approachAngle > 180) {
            approachAngle -= 360;
        } else if (approachAngle < -180) {
            approachAngle += 360;
        }

        targetPosition(approachAngle);
    }

    // Command taking fixed coordinates when built
    public Command trackBlue(double robotX, double robotY, double robotHeading) {
        return instant(() -> TrackBlue(robotX, robotY, robotHeading));
    }

}

