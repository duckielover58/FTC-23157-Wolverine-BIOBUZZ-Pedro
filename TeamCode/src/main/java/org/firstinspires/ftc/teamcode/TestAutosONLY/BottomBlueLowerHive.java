package org.firstinspires.ftc.teamcode.TestAutosONLY;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.Auto.Intake;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.ivy.Command;

import static org.firstinspires.ftc.teamcode.subsytems.globalConstants.*;

@Autonomous(name = "BottomBlueLowerHive")
public class BottomBlueLowerHive extends OpMode {

    private Follower follower;
    private Intake intake;
    private BottomShooter shooter;

    // Poses
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(83.5, 132.495, 90);
    private final Pose cp1 = p.of(83.5, 119.5, 90);
    private final Pose cp2 = p.of(111.5, 94.5, 0);
    private final Pose flower = p.of(127.6, 94.5, 0);
    private final Pose cp3 = p.of(117.5, 94.5, 0);
    private final Pose cp4 = p.of(115.5, 117.5, 0);
    private final Pose lowerHive = p.of(87.5, 109.5, 0);
    private final Pose cp5 = p.of(131.5, 119.5, 0);
    private final Pose cp6 = p.of(117.5, 46.5, 270);
    private final Pose park = p.of(130.5, 33.5, 270);

    private Path startToFlower() {
        return curve(startPose, cp1, cp2, flower).linear(startPose, flower);
    }

    private Path flowerToLowerHive() {
        return curve(flower, cp3, cp4, lowerHive).linear(flower, lowerHive);
    }

    private Path lowerHiveToPark() {
        return curve(lowerHive, cp5, cp6, park).linear(lowerHive, park);
    }

    private Command autoRoutine() {
        return sequential(
                shooter.shootingSequence(startPose, BLUE_2_X, BLUE_2_Y, 1300),
                intake.intakeBall(),
                follow(follower, startToFlower()),
                waitMs(1000),
                intake.intakeBallStop(),
                follow(follower, flowerToLowerHive()),
                shooter.shootingSequence(262.2, 1202),
                follow(follower, lowerHiveToPark())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);

        intake = new Intake(hardwareMap);
        shooter = new BottomShooter(hardwareMap);

        follower.setPose(startPose);
        follower.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        shooter.update();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        intake.stop();
        shooter.stop();
    }
}
