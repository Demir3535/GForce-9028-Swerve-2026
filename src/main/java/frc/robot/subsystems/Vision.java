package frc.robot.subsystems;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.LimelightHelpers;

/**
 * Limelight 3 ile MegaTag2 pose tahmini.
 * Her dongude robotun yonunu Limelight'a gonderir, gelen pose'u
 * drivetrain'in pose estimator'una (Kalman filtresi) ekler.
 *
 * Gyro yonu sahaya hizali degilse MegaTag2 yanlis/sicrayan pose verir.
 * Bu yuzden gyro sifirlama icin {@link #seedPoseCommand()} kullanilir:
 * MegaTag1 ile kisa sure olcum alip ortalamasiyla pozu BIR KEZ ayarlar.
 *
 * ONEMLI: Limelight web arayuzunde (http://limelight.local:5801)
 *  - AprilTag pipeline secili olmali
 *  - 2026 saha haritasi (field map) yuklu olmali
 *  - Kameranin robot uzerindeki konumu (Robot Space: ileri/yan/yukari + aci) dogru girilmeli
 */
public class Vision extends SubsystemBase {
    public static final String kLimelightName = "limelight";

    /** Bu hizdan hizli donerken MegaTag2 olcumu guvenilmez, reddediyoruz (derece/sn). */
    private static final double kMaxYawRateDegPerSec = 360.0;
    /** Bu mesafeden uzaktaki tag'lere guvenme (metre). */
    private static final double kMaxTagDistanceMeters = 4.0;
    /** Robot calisirken, mevcut pozdan bu kadar uzak olcumleri reddet (CTRE onerisi ~1 m). */
    private static final double kMaxJumpMeters = 1.0;

    /** Gyro sifirlarken MegaTag1 icin olcum suresi (sn) ve gereken en az olcum sayisi. */
    private static final double kSeedDurationSeconds = 0.5;
    /** Yeterli olcum gelmediyse en fazla bu kadar bekle (sn); sonra yedek davranisa don. */
    private static final double kSeedTimeoutSeconds = 2.0;
    private static final int kSeedMinSamples = 5;
    /** Seed icin tag mesafesi ve tek-tag belirsizlik (ambiguity) siniri. */
    private static final double kMaxSeedTagDistanceMeters = 4.0;
    private static final double kMaxSeedAmbiguity = 0.3;
    /** Sifirlamadan sonra bu sure (sn) icinde cekilmis kareleri kullanma. */
    private static final double kPostResetIgnoreSeconds = 0.1;

    private final CommandSwerveDrivetrain m_drivetrain;

    private double m_lastTimestamp = -1.0;
    private double m_lastResetFpgaTime = -1.0;

    // Seed olcum toplayicilari
    private final Timer m_seedTimer = new Timer();
    private double m_sumX, m_sumY, m_sumCos, m_sumSin;
    private int m_seedSamples;
    private double m_lastSeedStamp = -1.0;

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

    /**
     * Gyro sifirlama: ~0.5 sn boyunca MegaTag1 olcumlerini toplar, ortalamasiyla pozu ve yonu bir kez ayarlar.
     * Yeterli guvenilir tag olcumu yoksa eski davranisa doner (seedFieldCentric).
     * Robot disabled iken de calisir. Robotu kipirdatmadan basili tutmaya gerek yok, 0.5 sn sabit bekle.
     */
    public Command seedPoseCommand() {
        return new FunctionalCommand(
            () -> {
                m_seedTimer.restart();
                m_sumX = m_sumY = m_sumCos = m_sumSin = 0.0;
                m_seedSamples = 0;
                m_lastSeedStamp = -1.0;
            },
            this::collectSeedSample,
            interrupted -> {
                if (interrupted) {
                    return;
                }
                if (m_seedSamples >= kSeedMinSamples) {
                    Pose2d seed = new Pose2d(
                        m_sumX / m_seedSamples,
                        m_sumY / m_seedSamples,
                        new Rotation2d(m_sumCos, m_sumSin));
                    resetPoseAndNotify(seed);
                    SmartDashboard.putString("Vision/Seed", "MegaTag1 ile hizalandi (" + m_seedSamples + " olcum)");
                } else {
                    m_drivetrain.seedFieldCentric();
                    markReset();
                    SmartDashboard.putString("Vision/Seed", "Tag yetersiz (" + m_seedSamples + " olcum), sadece yon sifirlandi");
                }
            },
            // En az sure doldu ve yeterli olcum var ya da zaman asimi
            () -> (m_seedTimer.hasElapsed(kSeedDurationSeconds) && m_seedSamples >= kSeedMinSamples)
                || m_seedTimer.hasElapsed(kSeedTimeoutSeconds)
        ).ignoringDisable(true);
    }

    private void collectSeedSample() {
        var est = LimelightHelpers.getBotPoseEstimate_wpiBlue(kLimelightName);
        if (est == null || est.tagCount <= 0 || est.timestampSeconds == m_lastSeedStamp
            || est.avgTagDist >= kMaxSeedTagDistanceMeters) {
            return;
        }
        // Tek tag'de belirsizlik yuksekse (pose iki yone cevrilebilir) guvenme
        if (est.tagCount == 1 && est.rawFiducials != null && est.rawFiducials.length > 0
            && est.rawFiducials[0].ambiguity > kMaxSeedAmbiguity) {
            return;
        }
        m_lastSeedStamp = est.timestampSeconds;
        m_sumX += est.pose.getX();
        m_sumY += est.pose.getY();
        m_sumCos += est.pose.getRotation().getCos();
        m_sumSin += est.pose.getRotation().getSin();
        m_seedSamples++;
        SmartDashboard.putNumber("Vision/SeedSamples", m_seedSamples);
    }

    private void resetPoseAndNotify(Pose2d pose) {
        m_drivetrain.resetPose(pose);
        markReset();
        // getState() bir dongu eski kalabilir; yeni yonu Limelight'a hemen ver
        LimelightHelpers.SetRobotOrientation(kLimelightName, pose.getRotation().getDegrees(), 0, 0, 0, 0, 0);
    }

    private void markReset() {
        m_lastResetFpgaTime = Timer.getFPGATimestamp();
    }

    @Override
    public void periodic() {
        var state = m_drivetrain.getState();
        Pose2d current = state.Pose;
        double yawDeg = current.getRotation().getDegrees();
        double yawRateDeg = Units.radiansToDegrees(state.Speeds.omegaRadiansPerSecond);

        // MegaTag2 icin robotun yonunu (blue-origin saha koordinatinda) HER ZAMAN Limelight'a ver (disabled dahil)
        LimelightHelpers.SetRobotOrientation(kLimelightName, yawDeg, yawRateDeg, 0, 0, 0, 0);

        var estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(kLimelightName);

        boolean fresh = estimate != null && estimate.timestampSeconds != m_lastTimestamp;
        boolean afterReset = estimate != null
            && estimate.timestampSeconds > m_lastResetFpgaTime + kPostResetIgnoreSeconds;
        boolean nearCurrentPose = estimate != null
            && (DriverStation.isDisabled()
                || estimate.pose.getTranslation().getDistance(current.getTranslation()) < kMaxJumpMeters);

        boolean accepted = estimate != null
            && fresh
            && afterReset
            && nearCurrentPose
            && estimate.tagCount > 0
            && Math.abs(yawRateDeg) < kMaxYawRateDegPerSec
            && estimate.avgTagDist < kMaxTagDistanceMeters;

        if (estimate != null) {
            m_lastTimestamp = estimate.timestampSeconds;
        }

        if (accepted) {
            // Uzaklastikca olcume daha az guven. Aciyi gyro'dan aliyoruz (MegaTag2 aciyi zaten bizden aliyor).
            // Eski formul (0.3 + 0.2*d^2) 3 m'de ~2 m std dev veriyordu; Kalman filtresi olcume neredeyse hic
            // agirlik vermiyor, odometri duzelmiyordu. Daha guclu duzeltme icin kucultuldu.
            double xyStdDev = 0.1 + 0.05 * estimate.avgTagDist * estimate.avgTagDist / estimate.tagCount;
            m_drivetrain.addVisionMeasurement(
                estimate.pose,
                estimate.timestampSeconds,
                VecBuilder.fill(xyStdDev, xyStdDev, 9999999)
            );
        }

        SmartDashboard.putBoolean("Vision/HasTarget", hasTarget());
        SmartDashboard.putNumber("Vision/TagId", getVisibleTagId());
        SmartDashboard.putBoolean("Vision/MeasurementAccepted", accepted);
        SmartDashboard.putString("Vision/RejectReason",
            estimate == null ? "estimate yok"
            : !fresh ? "eski kare"
            : !afterReset ? "reset sonrasi bekleme"
            : !nearCurrentPose ? "mevcut pozdan >" + kMaxJumpMeters + " m uzak"
            : estimate.tagCount <= 0 ? "tag yok"
            : Math.abs(yawRateDeg) >= kMaxYawRateDegPerSec ? "donus hizi yuksek"
            : estimate.avgTagDist >= kMaxTagDistanceMeters ? "tag cok uzak"
            : "kabul");
    }
}
