package frc.robot.subsystems.arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.structure.structureOutput;

/** Physics sim implementation of ArmIO using proper PID control. */
public class ArmIOSim implements ArmIO {

  // --- Simulation constants ---
  private static final DCMotor ARM_MOTOR = DCMotor.getKrakenX60Foc(2);
  private static final double ARM_MOI = 0.001;
  private static final double GEAR_RATIO = ArmConstants.Pivot.gearRatio;

  private final DCMotorSim armSim;

  // --- PID controller ---
  private final PIDController pid = new PIDController(10.0, 0.0, 0.5);

  private double setpointRotations = 0.0;
  private double appliedVolts = 0.0;

  public ArmIOSim() {
    armSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(ARM_MOTOR, ARM_MOI, GEAR_RATIO), ARM_MOTOR);

    pid.setTolerance(0.01);
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {

    // --- PID CONTROL ---
    double currentPos = armSim.getAngularPositionRotations();
    double output = pid.calculate(currentPos, setpointRotations);

    appliedVolts = MathUtil.clamp(output, -12.0, 12.0);

    // --- SIM UPDATE ---
    armSim.setInputVoltage(appliedVolts);
    armSim.update(0.02);

    // --- STRUCTURE VISUALIZATION ---
    structureOutput.setPivotMotorRotations(currentPos);

    // --- INPUTS ---
    inputs.motorConnected = true;
    inputs.armMotorRotations = currentPos;
    inputs.armMotorVelocityRps = armSim.getAngularVelocityRadPerSec() / (2.0 * Math.PI);
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = Math.abs(armSim.getCurrentDrawAmps());
  }

  @Override
  public void setPosition(double rotations) {
    setpointRotations = rotations;
  }

  @Override
  public void resetPosition(double rotations) {
    armSim.setState(rotations * 2.0 * Math.PI, 0.0);
    pid.reset();
    setpointRotations = rotations;
  }
}
