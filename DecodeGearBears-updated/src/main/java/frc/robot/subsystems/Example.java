package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.Constants.*;

public class Example extends SubsystemBase {
    private SparkMax sMotor = new SparkMax(MotorID.ExampleMotor, MotorType.kBrushed);
    
    public void periodic(){
        System.out.println("hello");
    }

    public void setMotorSpeed(double speed) {
        sMotor.set(speed);
    }

}
