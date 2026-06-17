package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.AutoLog;

public interface ArmIO {
  @AutoLog
  public static class ArmIOInputs {
    public boolean motorConnected = false;
    public double armMotorRotations = 0.0;
    public double armMotorVelocityRps = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  default void updateInputs(ArmIOInputs inputs) {}

  default void setPosition(double rotations) {}

  default void resetPosition(double rotations) {}
}
