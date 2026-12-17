package frc.robot.commands;

import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;

public class PIDCommand extends Command {
    private DoubleConsumer setSpeedMethod;
    private DoubleSupplier getSpeedMethod;
    private double threshhold = 0;

    private PIDController pidController;

    /*
     * constructor that sets the PID controller, setSpeed method, getSpeed method, and the required subsystems.
     * remember adding the required subsystems means that no two commands running at the same time can have the same required subsystem.
     * This is for safety which means no two commands can access the same motor, if they could the motor could break.
     * @param pid -> the PID controller with the PID constants set.
     * @param setSpeed -> the setSpeed method used by the command to apply the PID calculations to the motor
     * @param getSpeed -> the getSpeed method used by the command to perforom the PID calculations, also ensures a proper PID feedback loop.
     * @param requirments -> a varargs parameter that is all the subystems you want to require for this command.
     */
    public PIDCommand(PIDController pid, DoubleConsumer setSpeed, DoubleSupplier getSpeed, Subsystem... requirements) {
        pidController = pid;
        setSpeedMethod = setSpeed;
        getSpeedMethod = getSpeed;

        addRequirements(requirements);
    }

    public PIDCommand(PIDController pid, DoubleConsumer setSpeed, DoubleSupplier getSpeed) {
        pidController = pid;
        setSpeedMethod = setSpeed;
        getSpeedMethod = getSpeed;
    }

    public void setSetpoint(double setpoint) {
        pidController.setSetpoint(setpoint);
    }

    public void setThreshold(double threshhold) {
        this.threshhold = threshhold;
    }

    @Override
    public void initialize() {
        pidController.setPID(
            SmartDashboard.getNumber("kP", 0), 
            SmartDashboard.getNumber("kI", 0), 
            SmartDashboard.getNumber("kD", 0));
    }

    @Override
    public void execute() {
        double currentPosition = getSpeedMethod.getAsDouble();
        double calcVelocity = pidController.calculate(currentPosition);
        setSpeedMethod.accept(calcVelocity);
    }

    @Override
    public void end(boolean interrupted) {
        setSpeedMethod.accept(0);
    }

    @Override
    public boolean isFinished() {
        return Math.abs(pidController.getError()) <= threshhold;
    }
}
