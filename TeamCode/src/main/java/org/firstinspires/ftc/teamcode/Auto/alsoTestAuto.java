package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.paths.Path.*;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous
public class alsoTestAuto extends OpMode {

    int xCoor = 0;
    int yCoor = 24;

    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(0,0,0);
    private final Pose park = p.of(24,24,0);
    private final Pose cp1 = p.of(0,24,0);

    private Path park() {
        return line(startPose, park).linear(startPose, park);
    }

    private Path goBack() {
        return line(park, startPose).linear(park, startPose);
    }

    private Path curveTest() {
        return curve(startPose, cp1, park).linear(startPose, park);
    }

    private Path curveReturn() {
        return curve(park, cp1, startPose).linear(park, startPose);
    }

    private Command autoRoutine() {
        return sequential(
                follow(follower, park()),
                follow(follower, goBack())
        );
    }

    private Command curveRoutine() {
        return  sequential(
                follow(follower, curveTest()),
                follow(follower, curveReturn())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
    }

    @Override
    public void start() {
        schedule(curveRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }
}
