package org.firstinspires.ftc.teamcode.subsytems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class PollenFlywheel {

    public final DcMotorEx flywheel;
    double kP = 0.0008;
    double kF = 0.006;
    double target = 740;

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
    double time = 0.48;

    double wheelDiameterMeters = 0.072; // 72mm Rhino wheel
    double ticksPerRev = 28.0; // encoder ticks per rev (default 1:1 motor)

    public PollenFlywheel(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, "Pollen Flywheel");
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void adjustTargetSpeedBlue(double robotX, double robotY) {
        if (robotY > 72.0) {
            blueX = blue2X;
            blueY = blue2Y;
        } else {
            blueX = blue1X;
            blueY = blue1Y;
        }

        double distInches = Math.hypot(blueX - robotX, blueY - robotY);
        double distMeters = distInches * 0.0254;

        double horizontalVel = distMeters / time;
        double verticalVel = Math.sqrt(2.0 * 9.81 * (vertTarget - launchHeight));

        double vBall = Math.hypot(horizontalVel, verticalVel);
        double vWheel = 2.0 * vBall; // single flywheel launcher with low-friction copper tape hood

        double wheelRps = vWheel / (Math.PI * wheelDiameterMeters);
        target = wheelRps * ticksPerRev;
    }

    public void adjustTargetSpeedRed(double robotX, double robotY) {
        if (robotY > 72.0) {
            redX = red2X;
            redY = red2Y;
        } else {
            redX = red1X;
            redY = red1Y;
        }

        double distInches = Math.hypot(redX - robotX, redY - robotY);
        double distMeters = distInches * 0.0254;

        double horizontalVel = distMeters / time;
        double verticalVel = Math.sqrt(2.0 * 9.81 * (vertTarget - launchHeight));

        double vBall = Math.hypot(horizontalVel, verticalVel);
        double vWheel = 2.0 * vBall;

        double wheelRps = vWheel / (Math.PI * wheelDiameterMeters);
        target = wheelRps * ticksPerRev;
    }

    public void Spin() {
        double currentVelocity = flywheel.getVelocity();
        double error = target - currentVelocity;

        double ff = kF * target;

        double output = ff + (kP * error);

        output = Math.max(0.0, Math.min(1.0, output));

        flywheel.setPower(output);
    }

    public void SpinBlue(double robotX, double robotY) {
        adjustTargetSpeedBlue(robotX, robotY);
        Spin();
    }

    public void SpinRed(double robotX, double robotY) {
        adjustTargetSpeedRed(robotX, robotY);
        Spin();
    }

    public void StopSpin() {
        flywheel.setPower(0);
    }

    public Command spin() {
        return instant(this::Spin);
    }

    public Command spinBlue(double robotX, double robotY) {
        return instant(() -> SpinBlue(robotX, robotY));
    }

    public Command spinRed(double robotX, double robotY) {
        return instant(() -> SpinRed(robotX, robotY));
    }

    public Command stopSpin() {
        return instant(this::StopSpin);
    }
}
