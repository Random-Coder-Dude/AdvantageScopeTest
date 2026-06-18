package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.trajectory.TrapezoidProfile.State;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.structure.structureOutput;

public class TelescopeIOSim implements TelescopeIO {

  private static final DCMotor telescopeGearbox = DCMotor.getKrakenX60Foc(2);
  private final DCMotorSim telescopeSim;

  private final ProfiledPIDController pid =
      new ProfiledPIDController(
          ArmConstants.Telescope.P,
          ArmConstants.Telescope.I,
          ArmConstants.Telescope.D,
          new Constraints(
              ArmConstants.Telescope.maxVelocity.in(MetersPerSecond),
              ArmConstants.Telescope.maxAcceleration.in(MetersPerSecondPerSecond)));

  private Voltage appliedVolts = Volts.of(0.0);

  public TelescopeIOSim() {
    telescopeSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(
                telescopeGearbox,
                ArmConstants.Telescope.moi.in(KilogramSquareMeters),
                1.0 / ArmConstants.Telescope.gearRatioMotorToOutput),
            telescopeGearbox);

    pid.setTolerance(0.01);
    pid.setGoal(0.0);
  }

  @Override
  public void updateInputs(TelescopeIOInputs inputs) {
    Distance telescopeLength =
        Meters.of(
            telescopeSim.getAngularPosition().in(Rotations)
                * ArmConstants.Telescope.rotationsToMeters);
    LinearVelocity telescopeVelocity =
        MetersPerSecond.of(
            telescopeSim.getAngularVelocity().in(RotationsPerSecond)
                * ArmConstants.Telescope.rotationsToMeters);
    Voltage output = Volts.of(pid.calculate(telescopeLength.in(Meters)));

    appliedVolts = Volts.of(MathUtil.clamp(output.in(Volts), -12.0, 12.0));

    telescopeSim.setInputVoltage(appliedVolts.in(Volts));
    telescopeSim.update(0.02);

    structureOutput.setTelescopeLength(telescopeLength);

    inputs.telescopeMotorConnected = true;
    inputs.telescopePosition = telescopeLength;
    inputs.telescopeVelocity = telescopeVelocity;
    inputs.telescopeMotorVoltage = appliedVolts;
    inputs.telescopetMotorCurrent = Amps.of(telescopeSim.getCurrentDrawAmps());
  }

  @Override
  public void setTelescopeLength(Distance extension) {
    pid.setGoal(extension.in(Meters));
  }

  @Override
  public void resetTelescopePosition(Distance length) {
    telescopeSim.setState(
        length.in(Meters) / ArmConstants.Telescope.rotationsToMeters * 2.0 * Math.PI, 0.0);
    pid.reset(
        new State(
            telescopeSim.getAngularPositionRotations() * ArmConstants.Telescope.rotationsToMeters,
            telescopeSim.getAngularVelocity().in(RotationsPerSecond)
                * ArmConstants.Telescope.rotationsToMeters));
  }
}
