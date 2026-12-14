package frc.robot.commands;

import java.util.Optional;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Vision;

/**
 * Limelight'in gordugu AprilTag'in onune, tag'e bakacak sekilde, yumusak (trapez profilli) yanasir.
 *
 * Mantik:
 *  1. Komut basladiginda Limelight'in gordugu tag ID'si alinir (tag yoksa komut hemen biter).
 *  2. Tag'in sahadaki konumu WPILib saha haritasindan okunur, onun onunde bir hedef pose hesaplanir.
 *  3. Robot pose'u (odometri + Limelight MegaTag2) ile hedefe duz bir cizgide,
 *     hizlanip yavaslayarak gidilir; ayni anda tag'e dogru doner.
 *
 * Tag gorunmez olsa bile hedef sabit kaldigi icin odometri ile yanasmaya devam eder.
 */
public class AlignToTag extends Command {
    /* ---------- AYARLANACAK DEGERLER ---------- */

    /** Robot merkezinin tag'den uzakligi (m). 0.9 m robot -> merkezden tampona 0.45 m, + birakilacak bosluk. */
    public static final double kDefaultDistanceFromTag = 0.55;

    /** Translation: max hiz (m/s) ve ivme (m/s^2). Daha yumusak icin dusurun. */
    private static final double kMaxDriveVelocity = 2.5;
    private static final double kMaxDriveAcceleration = 2.5;
    /** Rotation: max aci hizi (rad/s) ve ivme (rad/s^2). */
    private static final double kMaxRotVelocity = Math.PI * 1.5;
    private static final double kMaxRotAcceleration = Math.PI * 3.0;

    /** PID kazanclari: robotta test ederek ayarlayin. */
    private static final double kDriveP = 3.0, kDriveI = 0.0, kDriveD = 0.0;
    private static final double kRotP = 4.0, kRotI = 0.0, kRotD = 0.0;

    /** Hedefe bu kadar yaklasinca "vardi" sayilir. */
    private static final double kDriveToleranceMeters = 0.03;
    private static final double kRotToleranceRad = Math.toRadians(2.0);

    /**
     * Hedefe yakinken profil hizini (feedforward) kademeli kapat, sadece PID calissin.
     * Bu, son santimetrelerde salinimi/titremeyi onler.
     */
    private static final double kFFMinRadius = 0.05, kFFMaxRadius = 0.5;

    /* ------------------------------------------ */

    private static final AprilTagFieldLayout kFieldLayout =
        AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);

    private final CommandSwerveDrivetrain m_drivetrain;
    private final Vision m_vision;
    private final double m_distanceFromTag;
    private final double m_lateralOffset;

    private final ProfiledPIDController m_driveController = new ProfiledPIDController(
        kDriveP, kDriveI, kDriveD,
        new TrapezoidProfile.Constraints(kMaxDriveVelocity, kMaxDriveAcceleration));
    private final ProfiledPIDController m_rotController = new ProfiledPIDController(
        kRotP, kRotI, kRotD,
        new TrapezoidProfile.Constraints(kMaxRotVelocity, kMaxRotAcceleration));

    /* Hedef pose saha koordinatinda (blue origin) oldugu icin perspective BlueAlliance */
    private final SwerveRequest.FieldCentric m_request = new SwerveRequest.FieldCentric()
        .withForwardPerspective(ForwardPerspectiveValue.BlueAlliance)
        .withDriveRequestType(DriveRequestType.Velocity);

    private Pose2d m_targetPose = null;

    /**
     * @param distanceFromTag robot merkezinin tag yuzeyine uzakligi (m)
     * @param lateralOffset   tag'e bakarken saga(+)/sola(-) kayma (m), ortalamak icin 0
     */
    public AlignToTag(CommandSwerveDrivetrain drivetrain, Vision vision,
                      double distanceFromTag, double lateralOffset) {
        m_drivetrain = drivetrain;
        m_vision = vision;
        m_distanceFromTag = distanceFromTag;
        m_lateralOffset = lateralOffset;

        m_rotController.enableContinuousInput(-Math.PI, Math.PI);
        m_driveController.setTolerance(kDriveToleranceMeters);
        m_rotController.setTolerance(kRotToleranceRad);

        addRequirements(drivetrain);
    }

    public AlignToTag(CommandSwerveDrivetrain drivetrain, Vision vision) {
        this(drivetrain, vision, kDefaultDistanceFromTag, 0.0);
    }

    @Override
    public void initialize() {
        m_targetPose = null;

        int tagId = m_vision.getVisibleTagId();
        Optional<Pose2d> tagPose = kFieldLayout.getTagPose(tagId).map(p -> p.toPose2d());
        if (tagPose.isEmpty()) {
            SmartDashboard.putString("Align/Status", "Tag yok");
            return; // isFinished() true donecek
        }

        // Tag'in rotasyonu tag'den disari bakar. Tag'in onune git, 180 derece donerek tag'e bak.
        // Tag'e bakan robot icin "sag", tag'in kendi koordinatinda -Y'dir.
        m_targetPose = tagPose.get().transformBy(
            new Transform2d(new Translation2d(m_distanceFromTag, -m_lateralOffset), Rotation2d.k180deg));

        var state = m_drivetrain.getState();
        Pose2d current = state.Pose;
        ChassisSpeeds fieldSpeeds = ChassisSpeeds.fromRobotRelativeSpeeds(state.Speeds, current.getRotation());

        // Robotun mevcut hizini profile baslangic hizi olarak ver -> hareket halindeyken basilsa bile sarsilmaz
        Translation2d toTarget = m_targetPose.getTranslation().minus(current.getTranslation());
        double distance = toTarget.getNorm();
        double velocityTowardTarget = 0.0;
        if (distance > 1e-6) {
            velocityTowardTarget = (fieldSpeeds.vxMetersPerSecond * toTarget.getX()
                                  + fieldSpeeds.vyMetersPerSecond * toTarget.getY()) / distance;
        }
        // Kontrolcu "mesafe"yi 0'a indiriyor; hedefe yaklasmak mesafenin azalmasi demek
        m_driveController.reset(distance, -velocityTowardTarget);
        m_rotController.reset(current.getRotation().getRadians(), fieldSpeeds.omegaRadiansPerSecond);

        SmartDashboard.putString("Align/Status", "Tag " + tagId + "'e yanasiyor");
        SmartDashboard.putNumberArray("Align/TargetPose", new double[] {
            m_targetPose.getX(), m_targetPose.getY(), m_targetPose.getRotation().getDegrees()});
    }

    @Override
    public void execute() {
        if (m_targetPose == null) {
            return;
        }
        Pose2d current = m_drivetrain.getState().Pose;

        // --- Translation: hedefe dogru duz cizgide ---
        Translation2d fromTarget = current.getTranslation().minus(m_targetPose.getTranslation());
        double distance = fromTarget.getNorm();

        double ffScale = MathUtil.clamp((distance - kFFMinRadius) / (kFFMaxRadius - kFFMinRadius), 0.0, 1.0);
        double driveVelocity = m_driveController.calculate(distance, 0.0)
                             + m_driveController.getSetpoint().velocity * ffScale;
        if (m_driveController.atGoal()) {
            driveVelocity = 0.0;
        }
        // driveVelocity negatif (mesafe azaliyor) -> "hedeften robota" yonunun tersine, yani hedefe dogru
        Translation2d fieldVelocity = distance > 1e-6
            ? fromTarget.div(distance).times(driveVelocity)
            : Translation2d.kZero;

        // --- Rotation: tag'e bak ---
        double rotVelocity = m_rotController.calculate(
                current.getRotation().getRadians(), m_targetPose.getRotation().getRadians())
            + m_rotController.getSetpoint().velocity;
        if (m_rotController.atGoal()) {
            rotVelocity = 0.0;
        }

        m_drivetrain.setControl(m_request
            .withVelocityX(fieldVelocity.getX())
            .withVelocityY(fieldVelocity.getY())
            .withRotationalRate(rotVelocity));

        SmartDashboard.putNumber("Align/DistanceError", distance);
        SmartDashboard.putNumber("Align/AngleErrorDeg",
            current.getRotation().minus(m_targetPose.getRotation()).getDegrees());
    }

    @Override
    public boolean isFinished() {
        return m_targetPose == null
            || (m_driveController.atGoal() && m_rotController.atGoal());
    }

    @Override
    public void end(boolean interrupted) {
        m_drivetrain.setControl(new SwerveRequest.SwerveDriveBrake());
        SmartDashboard.putString("Align/Status", interrupted ? "Iptal edildi" : "Hizalandi");
    }
}
