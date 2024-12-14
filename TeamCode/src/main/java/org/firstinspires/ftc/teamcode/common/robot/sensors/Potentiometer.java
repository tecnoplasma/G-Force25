package org.firstinspires.ftc.teamcode.common.robot.sensors;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.AnalogSensor;

@Config
public class Potentiometer implements AnalogSensor {
    public static double INPUT_RANGE = 3.267;
    // in cm
    public static double SENSOR_MAX = Math.toRadians(270);
    private final AnalogInput Potentio;

    public Potentiometer(AnalogInput sensor){
        Potentio = sensor;
    }

    public void setSensorMax(double max) {
        SENSOR_MAX = max;
    }

    public double getAngle() {
        return SENSOR_MAX*(readRawVoltage()/INPUT_RANGE);
    }

    @Override
    public double readRawVoltage() {
        return Potentio.getVoltage();
    }
}