package org.firstinspires.ftc.teamcode.TestAutosONLY;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Flywheel Test", group = "Test")
public class FlywheelTest extends OpMode {

    private DcMotorEx flywheel;
    private double testPower = 0.8;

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
        if (gamepad1.dpad_up) {
            testPower = Math.min(1.0, testPower + 0.05);
        } else if (gamepad1.dpad_down) {
            testPower = Math.max(-1.0, testPower - 0.05);
        }

        // Control flywheel with gamepad buttons
        if (gamepad1.a) {
            flywheel.setPower(testPower);
        } else if (gamepad1.b) {
            flywheel.setPower(0.0);
        }

        // Telemetry feedback
        telemetry.addData("Flywheel Power Target", testPower);
        telemetry.addData("Flywheel Actual Power", flywheel.getPower());
        telemetry.addData("Flywheel Velocity", flywheel.getVelocity());
        telemetry.addData("Controls", "A: Spin, B: Stop, DPad Up/Down: Adjust Speed");
        telemetry.update();
    }
}
