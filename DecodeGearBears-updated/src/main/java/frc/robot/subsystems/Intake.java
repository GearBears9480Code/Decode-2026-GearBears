
package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.Constants.*;

public class Intake extends SubsystemBase {
    // defines all used motors with in sub system
    private SparkMax slideMotor = new SparkMax(MotorID.IntakeSlide, MotorType.kBrushed);
    private TalonFX vacuumMotor = new TalonFX(MotorID.IntakeVacuum);
    //constructor
    public Intake() {

    }
    public void periodic(){
        
    }
    // determines the speed of the motors
    public void setSlideMotorSpeed(double speed) {
        slideMotor.set(speed);
    }
    public void setVacuumMotorSpeed(double speed) {
        vacuumMotor.set(speed);
    }

}
