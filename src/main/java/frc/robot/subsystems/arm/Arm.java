package frc.robot.subsystems.arm;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Arm extends SubsystemBase {

  private final ArmIO io;
  private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();

  private double targetRotations = 0.0;

  public Arm(ArmIO io) {
    this.io = io;
  }

  public void periodic() {
    io.updateInputs(inputs); 
    Logger.processInputs("Arm", inputs);

    // Default control (position control example)
    io.setPosition(targetRotations);
  }

  // -------- Public API --------

  public void setAngleRotations(double rotations) {
    targetRotations = rotations;
  }

  public void addAngleRotations(double delta) {
    targetRotations += delta;
  }

  @AutoLogOutput(key = "Arm/TargetRotations")
  public double getTargetRotations() {
    return targetRotations;
  }

  @AutoLogOutput(key = "Arm/PositionRotations")
  public double getPositionRotations() {
    return inputs.armMotorRotations;
  }
}
