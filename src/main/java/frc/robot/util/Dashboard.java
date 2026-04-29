package frc.robot.util;

import edu.wpi.first.networktables.*;

public class Dashboard {







    // !!!! BABY MODE !!!! //
    // !!!! BABY MODE !!!! //
    // !!!! BABY MODE !!!! //
    // !!!! BABY MODE !!!! //

    // * PRESS "CTRL + S" TO SAVE THEN "ALT + D" TO DEPLOY * //
    private static final boolean BABYMODE = false;

    // !!!! BABY MODE !!!! //
    // !!!! BABY MODE !!!! //
    // !!!! BABY MODE !!!! //
    // !!!! BABY MODE !!!! //   

    






    private static final NetworkTable table = NetworkTableInstance.getDefault().getTable("Reflect");
    
    public static final NetworkTableEntry swapControllers = table.getEntry("swapControllers");
    public static final NetworkTableEntry reverseControls = table.getEntry("reverseControls");
    public static final NetworkTableEntry desaturateDrivetrain = table.getEntry("desaturateDrivetrain");
    public static final NetworkTableEntry babyMode = table.getEntry("babyMode");

    public static void init() {
        swapControllers.setBoolean(false);
        reverseControls.setBoolean(false);
        desaturateDrivetrain.setBoolean(false);
        babyMode.setBoolean(BABYMODE);
    }
}
