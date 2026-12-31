package org.firstinspires.ftc.teamcode.TestAutosONLY;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Flywheel Test", group = "Test")
public class FlywheelTest extends OpMode {

    private DcMotorEx flywheel;
    private double testPower = 0.8;
    private boolean lastUp, lastDown;

    @Override
    public void init() {
        try {
            flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        } catch (Exception e) {
            flywheel = hardwareMap.get(DcMotorEx.class, "Nectar Flywheel");
        }
        
        telemetry.addData("Status", "Initialized");
        telemetry.addData("Instructions", "Hold A to spin flywheel, B to stop, D-pad Up/Down to adjust power");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Adjust power with D-pad
        if (gamepad1.dpad_up && !lastUp) {
            testPower = Math.min(1.0, testPower + 0.05);
        } else if (gamepad1.dpad_down && !lastDown) {
            testPower = Math.max(-1.0, testPower - 0.05);
        }

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        flywheel.setPower(gamepad1.a && !gamepad1.b ? testPower : 0.0);

        // Telemetry feedback
        telemetry.addData("Flywheel Power Target", testPower);
        telemetry.addData("Flywheel Actual Power", flywheel.getPower());
        telemetry.addData("Flywheel Velocity", flywheel.getVelocity());
        telemetry.addData("Controls", "Hold A: Spin, B: Stop, DPad Up/Down: Adjust Speed");
        telemetry.update();
    }
}
