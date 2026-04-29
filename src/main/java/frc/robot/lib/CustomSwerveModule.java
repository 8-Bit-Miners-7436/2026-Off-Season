package frc.robot.lib;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.hardware.core.CoreCANcoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
// import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;

public class CustomSwerveModule {
    private final SparkMax driveMotor;
    private final SparkMax steerMotor;
    private final PIDController steerPID;
    private final CoreCANcoder steerEncoder;
    private final int moduleNumber;

    public CustomSwerveModule(int moduleNumber, String modulePosition) {
        this.moduleNumber = moduleNumber;
        // * Initializes Module's Drive And Steer Motors
        // Each Module Has 2 CAN IDs
        // This Allows Us To Simply Offset The Value By 2 For Each Motor
        driveMotor = new SparkMax(moduleNumber * 2, MotorType.kBrushless);
        steerMotor = new SparkMax(moduleNumber * 2 + 1, MotorType.kBrushless);

        // * Initializes The Motor Encoders For Angle And Positioning Feedback
        // Steer Motors Should Use The Built-In Swerve Casing Encoders
        steerEncoder = new CoreCANcoder(moduleNumber + 10);

        steerPID = new PIDController(2.2, 0.0, 0.008);
        steerPID.enableContinuousInput(-0.5, 0.5);
        steerPID.setTolerance(0.001);
    }

    public double getRot() {
        double steerMotorRot = steerEncoder.getAbsolutePosition().getValueAsDouble();
        Logger.recordOutput("Absolute Rotation: " + moduleNumber, steerMotorRot);
        return steerMotorRot;
    }

    public void updateState(SwerveModuleState newState) {
        // * Get Steer Motor Angle In Rotations
        double steerMotorRot = getRot();
        
        // * Optimizes Rotation Distance And Removes Wraparound
        // For Example: If The Motor Is At 180deg And The Driver
        // Pulls Directly Back On The Stick, Instead Of Turning
        // All The Way To 0deg, It Stays At 180deg
        newState.optimize(Rotation2d.fromRotations(steerEncoder.getAbsolutePosition().getValueAsDouble())); 
        Logger.recordOutput("AHHH Goal" + moduleNumber, newState.angle.getRotations());
        // newState.speedMetersPerSecond *= newState.angle.minus(Rotation2d.fromRotations(steerMotorRot)).getCos();
        
        // * Calculate Speed Based On Error Between The Target And Current Angle
        double steerSpeed = steerPID.calculate(-steerMotorRot, -newState.angle.getRotations());
        double driveSpeed = newState.speedMetersPerSecond;

        // * Pass Finalized Values/Instructions To Motors
        Logger.recordOutput("Swerve Module " + moduleNumber + " Speed", driveSpeed);
        Logger.recordOutput("Swerve Module " + moduleNumber + " R Rot", steerMotorRot);
        Logger.recordOutput("test_Current" + moduleNumber, steerEncoder.getAbsolutePosition().getValueAsDouble());
        Logger.recordOutput("test_Goal" + moduleNumber, newState.angle.getRotations());
        Logger.recordOutput("Current Speed" + moduleNumber, driveMotor.get());
        Logger.recordOutput("Current Out Amps" + moduleNumber, driveMotor.getOutputCurrent());
        steerMotor.set(steerSpeed);
        Logger.recordOutput("speed", driveSpeed);
        driveMotor.set(driveSpeed);
    }

    // * Sets Drive Motor Speed
    public void setDriveSpeed(double driveSpeed) {
        driveMotor.set(driveSpeed);
    }

    // * Zeros Out Motor Encoders to Correct Alignment
    public void resetEncoders() {
        steerEncoder.setPosition(0);
    }
}