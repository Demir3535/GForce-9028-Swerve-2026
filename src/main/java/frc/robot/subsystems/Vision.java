package frc.robot.subsystems;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.LimelightHelpers;

/**
 * Limelight 3 ile MegaTag2 pose tahmini.
 * Her dongude robotun yonunu Limelight'a gonderir, gelen pose'u
 * drivetrain'in pose estimator'una (Kalman filtresi) ekler.
 *
 * ONEMLI: Limelight web arayuzunde (http://limelight.local:5801)
 *  - AprilTag pipeline secili olmali
 *  - 2026 saha haritasi (field map) yuklu olmali
 *  - Kameranin robot uzerindeki konumu (Robot Space: ileri/yan/yukari + aci) dogru girilmeli
 */
public class Vision extends SubsystemBase {
    public static final String kLimelightName = "limelight";

    /** Bu hizdan hizli donerken MegaTag2 olcumu guvenilmez, reddediyoruz (derece/sn). */
    private static final double kMaxYawRateDegPerSec = 720.0;
    /** Bu mesafeden uzaktaki tag'lere guvenme (metre). */
    private static final double kMaxTagDistanceMeters = 4.0;

    private final CommandSwerveDrivetrain m_drivetrain;

    public Vision(CommandSwerveDrivetrain drivetrain) {
        m_drivetrain = drivetrain;
    }

    /** Limelight su an bir AprilTag goruyor mu? */
    public boolean hasTarget() {
        return LimelightHelpers.getTV(kLimelightName);
    }

    /** Gorulen ana AprilTag'in ID'si, yoksa -1. */
    public int getVisibleTagId() {
        if (!hasTarget()) {
            return -1;
        }
        return (int) LimelightHelpers.getFiducialID(kLimelightName);
    }

    @Override
    public void periodic() {
        var state = m_drivetrain.getState();
        double yawDeg = state.Pose.getRotation().getDegrees();
        double yawRateDeg = Units.radiansToDegrees(state.Speeds.omegaRadiansPerSecond);

        // MegaTag2 icin robotun yonunu (blue-origin saha koordinatinda) Limelight'a ver
        LimelightHelpers.SetRobotOrientation(kLimelightName, yawDeg, yawRateDeg, 0, 0, 0, 0);

        var estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(kLimelightName);

        boolean accepted = estimate != null
            && estimate.tagCount > 0
            && Math.abs(yawRateDeg) < kMaxYawRateDegPerSec
            && estimate.avgTagDist < kMaxTagDistanceMeters;

        if (accepted) {
            // Uzaklastikca olcume daha az guven. Aciyi gyro'dan aliyoruz (MegaTag2 aciyi zaten bizden aliyor).
            double xyStdDev = 0.3 + 0.2 * estimate.avgTagDist * estimate.avgTagDist / estimate.tagCount;
            m_drivetrain.addVisionMeasurement(
                estimate.pose,
                estimate.timestampSeconds,
                VecBuilder.fill(xyStdDev, xyStdDev, 9999999)
            );
        }

        SmartDashboard.putBoolean("Vision/HasTarget", hasTarget());
        SmartDashboard.putNumber("Vision/TagId", getVisibleTagId());
        SmartDashboard.putBoolean("Vision/MeasurementAccepted", accepted);
    }
}
