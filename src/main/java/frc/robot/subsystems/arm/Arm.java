package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Arm extends SubsystemBase {

  private final PivotIO pivotIO;
  private final ArmIOInputsAutoLogged pivotInputs = new ArmIOInputsAutoLogged();

  private final TelescopeIO telescopeIO;
  private final TelescopeIOInputsAutoLogged telescopeInputs = new TelescopeIOInputsAutoLogged();

  private Angle pivotAngleSetpoint = Radians.of(0.0);
  private Distance telescopeLengthSetpoint = Meters.of(0.0);

  public Arm(PivotIO pivot, TelescopeIO telescope) {
    this.pivotIO = pivot;
    this.telescopeIO = telescope;
  }

  public void periodic() {
    pivotIO.updateInputs(pivotInputs);
    telescopeIO.updateInputs(telescopeInputs);
    Logger.processInputs("Telescope", telescopeInputs);
    Logger.processInputs("Pivot", pivotInputs);

    pivotIO.setPivotPosition(pivotAngleSetpoint);
    telescopeIO.setTelescopeLength(telescopeLengthSetpoint);
  }

  public void setPivotAngle(Angle angle) {
    pivotAngleSetpoint = angle;
  }

  public void addPivotAngle(Angle delta) {
    pivotAngleSetpoint = pivotAngleSetpoint.plus(delta);
  }

  public void setTelescopeLengthSetpoint(Distance extension) {
    telescopeLengthSetpoint = extension;
  }

  public void addTelescopeLength(Distance delta) {
    telescopeLengthSetpoint = telescopeLengthSetpoint.plus(delta);
  }

  @AutoLogOutput(key = "Arm/Pivot Target Angle")
  public double getPivotTargetAngle() {
    return pivotAngleSetpoint.in(Radians);
  }

  @AutoLogOutput(key = "Arm/Pivot Real Position")
  public double getPivotPositionAngle() {
    return pivotInputs.pivotAngle.in(Radians);
  }

  @AutoLogOutput(key = "Arm/Telescope Target Distance")
  public double getTelescopeTargetLength() {
    return telescopeLengthSetpoint.in(Meters);
  }

  @AutoLogOutput(key = "Arm/Pivot Real Position")
  public double getTelescopePositionLength() {
    return telescopeInputs.telescopePosition.in(Meters);
  }
}
