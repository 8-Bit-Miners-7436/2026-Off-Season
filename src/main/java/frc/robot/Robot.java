package frc.robot;

import static edu.wpi.first.units.Units.Radians;

import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;

import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.XboxController;
import frc.robot.lib.CustomSwerveModule;
import frc.robot.util.Controls;
import frc.robot.util.Dashboard;

public class Robot extends LoggedRobot {
  // * Initializes Xbox Controller Object
  private XboxController DriverPad = Controls.getDriver();
  private XboxController OperatorPad = Controls.getOperator();
    
  // * Initializes Pigeon (Velocity/Gyro Info Provider)
  private final Pigeon2 pigeon = new Pigeon2(20);
  
  // * Declares Swerve Module Instruction Set
  private SwerveModuleState[] moduleStates;
  
  public Robot() {
    // * Starts The Connection To The Logger (AdvantageScope)
    Logger.addDataReceiver(new NT4Publisher());
    Logger.start();
    
    Dashboard.init();
  }

  // * Creates Kinematics Object:
  // * Stores Wheel Distances From Robot Center (in meters)
  private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(
      new Translation2d(0.314325, 0.2492375), // Front Left
      new Translation2d(0.314325, -0.2492375), // Front Right
      new Translation2d(-0.314325, 0.2492375), // Rear Left
      new Translation2d(-0.314325, -0.2492375) // Rear Right
  );

  // * Places Initialized Swerve Modules In An Array For Easy Access
  private final CustomSwerveModule[] modules = new CustomSwerveModule[] {
      new CustomSwerveModule(1, "Front Left"),
      new CustomSwerveModule(2, "Front Right"),
      new CustomSwerveModule(3, "Rear Left"),
      new CustomSwerveModule(4, "Rear Right")
  };

  private boolean yawToggle = false;
  @Override
  public void teleopPeriodic() {
    /// * Controller Input * ///
    
    // * Swaps Controllers Based On Dashboard Toggle
    Controls.update();
    DriverPad = Controls.getDriver();
    OperatorPad = Controls.getOperator();
    
    if (DriverPad.getYButtonPressed()) {
      yawToggle = !yawToggle;
      pigeon.setYaw(yawToggle ? 180 : 0);
    }

    /// * Driving * ///
    
    // * Gets Joystick Values
    double vx = -DriverPad.getLeftY(); // Forward/Backward movement
    double vy = -DriverPad.getLeftX(); // Strafing movement
    double omega = -DriverPad.getRightX(); // Rotational movement
    
    boolean reverseControls = Dashboard.reverseControls.getBoolean(false);
    if (reverseControls) {
      vx *= -1;
      vy *= -1;
      omega *= -1;
    }

    // * Converts Pigeon Angle To Usable Rotation Data
    double robotAngle = pigeon.getYaw().getValue().in(Radians);
    Rotation2d robotRotations = Rotation2d.fromRadians(robotAngle);
    
    // * Converts Joystick Inputs Into Field Relative Movement Data
    ChassisSpeeds chassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
      vx, vy, omega, robotRotations
    );
    
    // * Decodes Movement Data Into Swerve Module Instructions (States)
    moduleStates = kinematics.toSwerveModuleStates(
        chassisSpeeds
    );

    // * Limits Wheel Rotation Speed To Limit Battery Strain
    // * Uncomment If Experiencing Brownout Issues
    if (Dashboard.desaturateDrivetrain.getBoolean(false)) {
      SwerveDriveKinematics.desaturateWheelSpeeds(moduleStates, 0.5);
    }

    // * Sends General Driving Diagnostics To Logger
    Logger.recordOutput("RobotRotation", pigeon.getRotation2d()); // Pigeon

    // Rotation Data
    Logger.recordOutput("ChassisSpeeds", chassisSpeeds); // Directional Movement Data
    Logger.recordOutput("ModuleStates", moduleStates); // Individual Module States

    // * Passes Instructions To Each Swerve Module
    int i = 0;
    for (SwerveModuleState state : moduleStates) {
      modules[i++].updateState(state);
    }
  }


  @Override
  public void testInit() {
    // ! COMMENT ME TO DISABLE PIGEON RESET
    // pigeon.reset();


    // ! COMMENT ME TO DISABLE WHEEL ALIGNMENT RESET
    for (CustomSwerveModule module : modules) {
      module.resetEncoders();
    }
  }

  @Override
  public void testPeriodic() {
    // SwerveModuleState alignedState = new SwerveModuleState();
    // alignedState.angle = Rotation2d.fromRotations(0);
    // alignedState.speedMetersPerSecond = 0;
    // for (CustomSwerveModule module : modules) {
    //   module.updateState(alignedState);
    // }
  }
}