package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;

public interface TelescopeIO {
  @AutoLog
  public static class TelescopeIOInputs {
    public boolean telescopeMotorConnected = false;
    public Distance telescopePosition = Meters.of(0.0);
    public LinearVelocity telescopeVelocity = MetersPerSecond.of(0.0);
    public Voltage telescopeMotorVoltage = Volts.of(0.0);
    public Current telescopetMotorCurrent = Amps.of(0.0);
  }

  default void updateInputs(TelescopeIOInputs inputs) {}

  default void setTelescopeLength(Distance extension) {}

  default void resetTelescopePosition(Distance length) {}
}
