package org.firstinspires.ftc.teamcode.vcsc.subsystems.turret;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@Configurable
public class FlywheelConstants {
    public static double p = 39.5;
    public static double i = 0;
    public static double d = 34;
    public static double f = 23;
    public static double flywheelRPM = 2850;
    public static double hoodAnglePos = 0.02;

    private static boolean isAuto = false;
    // for panels
    // true means change, false means don't change
    public static boolean shouldVoltageAffect = true;

    public static void defaults() {
        if (isAuto) {
            double p = 39.5;
            double i = 0;
            double d = 34;
            double f = 23;
            double flywheelRPM = 2850;
            double hoodAnglePos = 0;
        } else {
            double p = 39.5;
            double i = 0;
            double d = 34;
            double f = 23;
            double flywheelRPM = 2850;
            double hoodAnglePos = 0;
        }
    }

    public static void loop(VoltageSensor voltSensor) {
        // update pidf and flywheel depending on robot pos and best place to put it
    }

    public static void setIsAuto(boolean isAuto) {
        FlywheelConstants.isAuto = isAuto;
    }
}
