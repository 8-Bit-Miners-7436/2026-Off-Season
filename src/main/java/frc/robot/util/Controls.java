package frc.robot.util;

import edu.wpi.first.wpilibj.XboxController;

public class Controls {
    private static final XboxController controller0 = new XboxController(0);
    private static final XboxController controller1 = new XboxController(1);

    public static boolean swapped = false;

    public static void update() {
        swapped = Dashboard.swapControllers.getBoolean(swapped);
    }

    public static XboxController getDriver() {
        return swapped ? controller0 : controller1;
    }
    public static XboxController getOperator() {
        return swapped ? controller1 : controller0;
    }
}
