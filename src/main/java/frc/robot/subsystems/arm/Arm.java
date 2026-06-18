package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Arm extends SubsystemBase {

  private final ArmIO io;
  private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();

  private Angle targetAngle = Radians.of(0.0);

  public Arm(ArmIO io) {
    this.io = io;
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Arm", inputs);

    io.setPivotPosition(targetAngle);
  }

  public void setPivotAngle(Angle angle) {
    targetAngle = angle;
  }

  public void addPivotAngle(Angle delta) {
    targetAngle = targetAngle.plus(delta);
  }

  @AutoLogOutput(key = "Arm/Pivot Target Angle")
  public double getTargetAngle() {
    return targetAngle.in(Radians);
  }

  @AutoLogOutput(key = "Arm/Pivot Real Position")
  public double getPositionAngle() {
    return inputs.pivotAngle.in(Radians);
  }
}
