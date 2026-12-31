package org.firstinspires.ftc.teamcode.subsytems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.subsytems.globalConstants.*;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class PollenFlywheel {

    public final DcMotorEx flywheel;
    private double target = FLYWHEEL_DEFAULT_TARGET;
    private boolean enabled;

    private boolean otherBlueHive;
    private boolean otherRedHive;

    public PollenFlywheel(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, "Pollen Flywheel");
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void adjustTargetSpeedBlue(double robotX, double robotY) {
        boolean second = (robotY > 72) != otherBlueHive;
        double blueX = second ? BLUE_2_X : BLUE_1_X;
        double blueY = second ? BLUE_2_Y : BLUE_1_Y;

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
        boolean second = (robotY > 72) != otherRedHive;
        double redX = second ? RED_2_X : RED_1_X;
        double redY = second ? RED_2_Y : RED_1_Y;

        double distInches = Math.hypot(redX - robotX, redY - robotY);
        double distMeters = distInches * 0.0254;

        double horizontalVel = distMeters / TIME;
        double verticalVel = Math.sqrt(2.0 * 9.81 * (VERT_TARGET - LAUNCH_HEIGHT));

        double vBall = Math.hypot(horizontalVel, verticalVel);
        double vWheel = 2.0 * vBall;

        double wheelRps = vWheel / (Math.PI * WHEEL_DIAMETER_METERS);
        target = wheelRps * TICKS_PER_REV;
    }

    public void setTarget(double ticksPerSecond) {
        if (ticksPerSecond > 0 && Double.isFinite(ticksPerSecond)) {
            target = ticksPerSecond;
            enabled = true;
        } else {
            StopSpin();
        }
    }

    public double getTarget() {
        return enabled ? target : 0;
    }

    public void Spin() {
        setTarget(target);
    }

    // Call once per OpMode loop after Scheduler.execute(), including during Ivy waits.
    public void update() {
        if (!enabled) return;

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
        } else {
            StopSpin();
        }
    }

    public void SpinRed(double robotX, double robotY, boolean magEmpty) {
        if (!magEmpty) {
            adjustTargetSpeedRed(robotX, robotY);
            Spin();
        } else {
            StopSpin();
        }
    }

    public void StopSpin() {
        enabled = false;
        flywheel.setPower(0);
    }

    public void SwitchBlue() {
        otherBlueHive = !otherBlueHive;
    }

    public void SwitchRed() {
        otherRedHive = !otherRedHive;
    }

    public Command spin(double ticksPerSecond) {
        return instant(() -> setTarget(ticksPerSecond));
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
