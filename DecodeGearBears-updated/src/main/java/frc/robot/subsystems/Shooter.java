package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.Constants.*;

public class Shooter extends SubsystemBase {
    // defines all used motors with in sub system
    private SparkMax turretMotor = new SparkMax(MotorID.ShooterTurret, MotorType.kBrushless);
    private SparkMax hoodMotor = new SparkMax(MotorID.ShooterHood, MotorType.kBrushed);
    private TalonFX flyMotor = new TalonFX(MotorID.ShooterFlywheel);
    //constructor
    public Shooter() {

    }

    public void periodic(){
        
    }
    // determines the speed of the motors
    public void setTurretMotorSpeed(double speed) {
        turretMotor.set(speed);
    }
    public void setHoodMotorSpeed(double speed) {
        hoodMotor.set(speed);
    }
    public void setFlyMotorSpeed(double speed) {
        flyMotor.set(speed);
    }

}
