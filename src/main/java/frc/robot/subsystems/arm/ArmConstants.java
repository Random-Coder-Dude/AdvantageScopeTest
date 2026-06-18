package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;

import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.MomentOfInertia;

public class ArmConstants {
  public static class Pivot {
    public static double gearRatioMotorToOutput = 201.6;
    public static MomentOfInertia moi = KilogramSquareMeters.of(0.01);
    public static AngularVelocity maxVelocity = DegreesPerSecond.of(180);
    public static AngularAcceleration maxAcceleration = DegreesPerSecondPerSecond.of(360);

    public static double P = 20.0;
    public static double I = 0.0;
    public static double D = 20.0;
  }

  public static class Telescope {
    public static double gearRatioMotorToOutput = 50.0;
    public static double rotationsToMeters = 5.0;
    public static MomentOfInertia moi = KilogramSquareMeters.of(0.001);
    public static LinearVelocity maxVelocity = MetersPerSecond.of(5.0);
    public static LinearAcceleration maxAcceleration = MetersPerSecondPerSecond.of(15.0);

    public static double P = 1.0;
    public static double I = 0.0;
    public static double D = 1.0;
  }
}
