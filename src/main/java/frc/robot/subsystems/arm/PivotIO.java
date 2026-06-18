package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;

public interface PivotIO {
  @AutoLog
  public static class ArmIOInputs {
    public boolean pivotMotorConnected = false;
    public Angle pivotAngle = Radians.of(0.0);
    public AngularVelocity pivotVelocity = RadiansPerSecond.of(0.0);
    public Voltage pivotMotorVoltage = Volts.of(0.0);
    public Current pivotMotorCurrent = Amps.of(0.0);
  }

  default void updateInputs(ArmIOInputs inputs) {}

  default void setPivotPosition(Angle angle) {}

  default void resetPivotPosition(Angle angle) {}
}
