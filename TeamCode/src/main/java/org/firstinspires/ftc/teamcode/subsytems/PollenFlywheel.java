package org.firstinspires.ftc.teamcode.subsytems;

import  com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import static com.pedropathing.ivy.commands.Commands.instant;



public class PollenFlywheel {

    public final DcMotorEx flywheel;
    double kP = 0.0008;
    double kF = 0.006;
    double target = 740;

    public PollenFlywheel(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, "Pollen Flywheel");
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    };

    public void Spin() {
        double currentVelocity = flywheel.getVelocity();
        double error = target - currentVelocity;

        double ff = kF * target;

        double output = ff + (kP * error);

        output = Math.max(0.0, Math.min(1.0, output));

        flywheel.setPower(output);

    }

    public void StopSpin() {
        flywheel.setPower(0);
    }

    public Command spin() {
        return instant(this::Spin);
    }

    public Command stopSpin() {
        return instant(this::StopSpin);
    }
}
