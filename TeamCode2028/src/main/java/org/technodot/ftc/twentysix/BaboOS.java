package org.technodot.ftc.twentysix;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.technodot.ftc.twentysix.common.Alliance;
import org.technodot.ftc.twentysix.robocore.Device;
import org.technodot.ftc.twentysix.robocore.DeviceDrive;
import org.technodot.ftc.twentysix.robocore.DeviceEncoder;
import org.technodot.ftc.twentysix.robocore.DeviceExtake;
import org.technodot.ftc.twentysix.robocore.DeviceIntake;
import org.technodot.ftc.twentysix.robocore.DeviceOctoQuad;
import org.technodot.ftc.twentysix.robocore.DeviceTransfer;
import org.technodot.ftc.twentysix.robocore.DeviceTurret;
import org.technodot.ftc.twentysix.robocore.DeviceVoltage;

import java.util.Arrays;
import java.util.List;
import java.util.function.Consumer;

@TeleOp(name="BaboOS", group="TechnoCode")
public class BaboOS extends OpMode {

    private List<Device> devices;

    public static Alliance alliance = Alliance.BLUE;

    List<LynxModule> lynxModules;

    private double lastRuntime = 0;

    protected void config() {
        alliance = Alliance.BLUE;
    }

    @Override
    public void init() {
        this.config();

        lynxModules = hardwareMap.getAll(LynxModule.class);
        lynxModules.forEach(l -> l.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL));

        devices = Arrays.asList(new DeviceOctoQuad(), new DeviceDrive(), new DeviceIntake(), new DeviceTransfer(), new DeviceExtake(), new DeviceTurret(), new DeviceEncoder(), new DeviceVoltage());
        devices.forEach((d) -> d.setup(hardwareMap, telemetry, alliance));

        beginStage(Device::init);
        pushTelemetry("initialized");
    }

    @Override
    public void init_loop() {
        beginStage(Device::init_loop);
        pushTelemetry("initialized");
    }

    @Override
    public void start() {
        beginStage(Device::start);
        pushTelemetry("starting");
    }

    @Override
    public void loop() {
        // moved the Device::loop calls to after the TeleOp logic.
        // 1.
        // Device::loop is meant for **executing** queued commands that require **PERSISTENT** code to run.
        // Executing queued commands *the cycle after* is a terrible idea.
        // 2.
        // SENSORS SHOULD **NEVER** BE IN READ LOOPS FOR PERFORMANCE REASONS!!!
        // FETCH DATA EACH CYCLE ONLY WHEN REQUIRED **OR ELSE**

        DeviceDrive.setRobotCentricDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        DeviceIntake.setPower(gamepad1.left_trigger);
        DeviceExtake.setVelocity(gamepad1.right_trigger > 0.5 ? 1300 : 0);
        if (gamepad1.right_trigger > 0.5 && Math.abs(DeviceExtake.getErrorTicksPerSec()) < 20) DeviceTransfer.open();
        else DeviceTransfer.close();
        if (gamepad1.a) DeviceIntake.setFlowerDown();
        if (gamepad1.b) DeviceIntake.setFlowerUp();
        if (gamepad1.right_bumper) DeviceTurret.setHeadingTarget(DeviceTurret.getHeadingTarget() + 1.0);
        if (gamepad1.left_bumper) DeviceTurret.setHeadingTarget(DeviceTurret.getHeadingTarget() - 1.0);
        if (gamepad1.dpadUpWasPressed()) DeviceTurret.setHeadingTarget(0);
        if (gamepad1.dpadRightWasPressed()) DeviceTurret.setHeadingTarget(90);
        if (gamepad1.dpadDownWasPressed()) DeviceTurret.setHeadingTarget(180);
        if (gamepad1.dpadLeftWasPressed()) DeviceTurret.setHeadingTarget(270);

        beginStage(Device::loop);
        pushTelemetry("running");
    }

    @Override
    public void stop() {
        beginStage(Device::stop);
        pushTelemetry("stopped");
    }

    private void beginStage(Consumer<Device> deviceMethod) {
        lynxModules.forEach(LynxModule::clearBulkCache);
        devices.forEach(deviceMethod);
    }

    private void pushTelemetry(String status) {
        double currentRuntime = getRuntime();
        telemetry.addData("t", (currentRuntime - lastRuntime) * 1000);
        lastRuntime = currentRuntime;

        telemetry.addData("status", status);
        telemetry.update();
    }
}
