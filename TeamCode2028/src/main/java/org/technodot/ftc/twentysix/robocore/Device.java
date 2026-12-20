package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.technodot.ftc.twentysix.common.Alliance;

public abstract class Device {

    protected HardwareMap h;
    protected Telemetry t;
    protected Alliance a = Alliance.BLUE;

    public void setup(HardwareMap hardwareMap, Telemetry telemetry, Alliance alliance) {
        this.h = hardwareMap;
        this.t = telemetry;
        this.a = alliance;
    }

    public abstract void init();

    public abstract void init_loop();

    public abstract void start();

    public abstract void loop();

    public abstract void stop();
}