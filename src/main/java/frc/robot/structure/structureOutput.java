package frc.robot.structure;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import org.littletonrobotics.junction.Logger;

public class structureOutput {
  private static Angle pivotAngle = Radians.of(0);
  private static Distance telescopeLength = Meters.of(0);

  private structureOutput() {}

  public static void setPivotAngle(Angle angle) {
    pivotAngle = angle;
  }

  public static void setTelescopeLength(Distance extension) {
    telescopeLength = extension;
  }

  public static void logComponents() {
    Translation3d pivotTranslation = new Translation3d(-0.3138778838, 0, 0.3557445514);
    Translation3d wristTranslation = new Translation3d(0.3692525, 0, 0.219075);

    Pose3d stage0 =
        new Pose3d()
            .plus(new Transform3d(pivotTranslation, new Rotation3d(0, -pivotAngle.in(Radians), 0)));

    Pose3d stage1 =
        stage0.plus(new Transform3d(telescopeLength.div(2).in(Meters), 0, 0, new Rotation3d()));
    Pose3d stage2 =
        stage1.plus(new Transform3d(telescopeLength.div(2).in(Meters), 0, 0, new Rotation3d()));
    Pose3d stationaryWrist = stage2.plus(new Transform3d());

    Pose3d wrist =
        stationaryWrist.plus(
            new Transform3d(wristTranslation.minus(pivotTranslation), new Rotation3d(0, 0, 0)));

    Pose3d[] sim = {new Pose3d(), stage0, stage1, stage2, stationaryWrist, wrist};

    Logger.recordOutput("Mechanisms", sim);
  }
}
