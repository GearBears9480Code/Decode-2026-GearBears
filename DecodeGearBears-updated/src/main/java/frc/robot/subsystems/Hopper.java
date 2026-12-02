
package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.Constants.*;

public class Hopper extends SubsystemBase {
    // defines all used motors with in sub system
    private SparkMax hopperSpindexerMotor = new SparkMax(MotorID.HopperSpindexer, MotorType.kBrushless);
    private TalonFX hopperKickerMotor = new TalonFX(MotorID.HopperKicker);
    //constructor
    public Hopper() {

    }

    public void periodic(){
        
    }
    // determines the speed of the motors
    public void sethopperSpindexerMotorSpeed(double speed) {
        hopperSpindexerMotor.set(speed);
    }
    public void sethopperKickerMotorSpeed(double speed) {
        hopperKickerMotor.set(speed);
    }

}
