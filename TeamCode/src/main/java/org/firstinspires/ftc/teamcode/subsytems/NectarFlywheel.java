package org.firstinspires.ftc.teamcode.subsytems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.subsytems.globalConstants.*;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class NectarFlywheel {

    public final DcMotorEx flywheel;
    double target = FLYWHEEL_DEFAULT_TARGET;

    double blueX = BLUE_1_X;
    double blueY = BLUE_1_Y;
    double redX = RED_1_X;
    double redY = RED_1_Y;

    public NectarFlywheel(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, "Nectar Flywheel");
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void adjustTargetSpeedBlue(double robotX, double robotY) {
        if (robotY > 72.0) {
            blueX = BLUE_2_X;
            blueY = BLUE_2_Y;
        } else {
            blueX = BLUE_1_X;
            blueY = BLUE_1_Y;
        }

        double distInches = Math.hypot(blueX - robotX, blueY - robotY);
        double distMeters = distInches * 0.0254;

        double horizontalVel = distMeters / TIME;
        double verticalVel = Math.sqrt(2.0 * 9.81 * (VERT_TARGET - LAUNCH_HEIGHT));

        double vBall = Math.hypot(horizontalVel, verticalVel);
        double vWheel = 2.0 * vBall; // single flywheel launcher with low-friction copper tape hood

        double wheelRps = vWheel / (Math.PI * WHEEL_DIAMETER_METERS);
        target = wheelRps * TICKS_PER_REV;
    }

    public void adjustTargetSpeedRed(double robotX, double robotY) {

        if (robotY > 72.0) {
            redX = RED_2_X;
            redY = RED_2_Y;
        } else {
            redX = RED_1_X;
            redY = RED_1_Y;
        }

        double distInches = Math.hypot(redX - robotX, redY - robotY);
        double distMeters = distInches * 0.0254;

        double horizontalVel = distMeters / TIME;
        double verticalVel = Math.sqrt(2.0 * 9.81 * (VERT_TARGET - LAUNCH_HEIGHT));

        double vBall = Math.hypot(horizontalVel, verticalVel);
        double vWheel = 2.0 * vBall;

        double wheelRps = vWheel / (Math.PI * WHEEL_DIAMETER_METERS);
        target = wheelRps * TICKS_PER_REV;

    }

    public void Spin() {
        double currentVelocity = flywheel.getVelocity();
        double error = target - currentVelocity;

        double ff = FLYWHEEL_KF * target;

        double output = ff + (FLYWHEEL_KP * error);

        output = Math.max(0.0, Math.min(1.0, output));

        flywheel.setPower(output);
    }

    public void SpinBlue(double robotX, double robotY, boolean magEmpty) {
        if (!magEmpty) {
            adjustTargetSpeedBlue(robotX, robotY);
            Spin();
        }
    }

    public void SpinRed(double robotX, double robotY, boolean magEmpty) {
        if (!magEmpty) {
            adjustTargetSpeedRed(robotX, robotY);
            Spin();
        }
    }

    public void StopSpin() {
        flywheel.setPower(0);
    }

    public void SwitchBlue() {
        blueX = BLUE_2_X;
        blueY = BLUE_2_Y;
    }

    public void SwitchRed() {
        redX = RED_2_X;
        redY = RED_2_Y;
    }

    public Command spin() {
        return instant(this::Spin);
    }

    public Command spinBlue(double robotX, double robotY, boolean magEmpty) {
        return instant(() -> SpinBlue(robotX, robotY, magEmpty));
    }

    public Command spinRed(double robotX, double robotY, boolean magEmpty) {
        return instant(() -> SpinRed(robotX, robotY, magEmpty));
    }

    public Command stopSpin() {
        return instant(this::StopSpin);
    }

    public Command switchBlue() {
        return instant(this::SwitchBlue);
    }

    public Command switchRed() {
        return instant(this::SwitchRed);
    }
}
