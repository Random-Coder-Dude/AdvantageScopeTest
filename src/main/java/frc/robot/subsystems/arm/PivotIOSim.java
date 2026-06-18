package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.trajectory.TrapezoidProfile.State;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.structure.structureOutput;

public class PivotIOSim implements PivotIO {

  private static final DCMotor pivotGearbox = DCMotor.getKrakenX60Foc(2);
  private final DCMotorSim armSim;

  private final ProfiledPIDController pid =
      new ProfiledPIDController(
          ArmConstants.Pivot.P,
          ArmConstants.Pivot.I,
          ArmConstants.Pivot.D,
          new Constraints(
              ArmConstants.Pivot.maxVelocity.in(RadiansPerSecond),
              ArmConstants.Pivot.maxAcceleration.in(RadiansPerSecondPerSecond)));

  private Voltage appliedVolts = Volts.of(0.0);

  public PivotIOSim() {
    armSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(
                pivotGearbox,
                ArmConstants.Pivot.moi.in(KilogramSquareMeters),
                1.0 / ArmConstants.Pivot.gearRatioMotorToOutput),
            pivotGearbox);

    pid.setTolerance(0.01);
    pid.setGoal(0.0);
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    Angle pivotPosition = armSim.getAngularPosition();
    AngularVelocity pivotVelocity = armSim.getAngularVelocity();
    Voltage output = Volts.of(pid.calculate(pivotPosition.in(Radians)));

    appliedVolts = Volts.of(MathUtil.clamp(output.in(Volts), -12.0, 12.0));

    armSim.setInputVoltage(appliedVolts.in(Volts));
    armSim.update(0.02);

    structureOutput.setPivotAngle(pivotPosition);

    inputs.pivotMotorConnected = true;
    inputs.pivotAngle = pivotPosition;
    inputs.pivotVelocity = pivotVelocity;
    inputs.pivotMotorVoltage = appliedVolts;
    inputs.pivotMotorCurrent = Amps.of(armSim.getCurrentDrawAmps());
  }

  @Override
  public void setPivotPosition(Angle angle) {
    pid.setGoal(angle.in(Radians));
  }

  @Override
  public void resetPivotPosition(Angle angle) {
    armSim.setState(angle.in(Radians), 0.0);
    pid.reset(new State(armSim.getAngularPositionRad(), armSim.getAngularVelocityRadPerSec()));
  }
}
