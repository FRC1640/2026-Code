package frc.robot.util.autoalign.system.controller.impl;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import com.pathplanner.lib.config.PIDConstants;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import frc.robot.constants.RobotPIDConstants;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.util.autoalign.system.controller.AlignControllerBase;
import frc.robot.util.autoalign.system.events.ECompleteReachPoint;
import frc.robot.util.autoalign.system.pointprovider.IAlignPointProvider;

public class PolarAlignController extends AlignControllerBase {
  private final PIDController R_PID;
  private final PIDController THETA_PID;
  private final PIDController ROTATION_PID;

  private final SlewRateLimiter R_SLEW_RATE_LIMITER;
  private final SlewRateLimiter TANGENTIAL_SLEW_RATE_LIMITER;
  private final double maxAccelerationMetersPerSecondSquared = 3;

  private final double OUTPUT_DEADBAND = 0.1;
  private final double TRANSLATION_DEADBAND = 0.1;
  private final double ROTATION_DEADBAND = Units.degreesToRadians(5);

  private Supplier<Rotation2d> entryAngle;
 
  public PolarAlignController(IAlignPointProvider pointProvider, Supplier<Rotation2d> entryAngle) {
    super(pointProvider);
    this.entryAngle = entryAngle;
    R_PID = RobotPIDConstants.constructPID(new PIDConstants(0.3,0,0.001));
    THETA_PID = RobotPIDConstants.constructPID(new PIDConstants(0.3,0,0.001));
    THETA_PID.enableContinuousInput(-Math.PI, Math.PI);
    ROTATION_PID = RobotPIDConstants.constructPID(new PIDConstants(0.3,0,0.001));
    // re0 this, not tuned

    R_SLEW_RATE_LIMITER = new SlewRateLimiter(maxAccelerationMetersPerSecondSquared);
    TANGENTIAL_SLEW_RATE_LIMITER = new SlewRateLimiter(maxAccelerationMetersPerSecondSquared);
    triggerEventManager.registerEventTrigger(() -> isFinished(), () -> new ECompleteReachPoint());
  }

  @Override
  public ChassisSpeeds calculate(ChassisSpeeds measuredSpeeds) {
    Pose2d robot = pointProvider.getRobotPose();
    Pose2d target = pointProvider.getTargetPose();

    Translation2d translation = target.getTranslation().minus(robot.getTranslation());
    double r = translation.getNorm();
    Rotation2d theta = translation.getAngle();
    Rotation2d entryAngle = this.entryAngle.get();

    Logger.recordOutput("PolarAlignDebug/R", r);
    Logger.recordOutput("PolarAlignDebug/Theta", theta);

    double vR = -R_PID.calculate(r, 0);
    vR = MathUtil.clamp(vR, -1, 1);
    vR = MathUtil.applyDeadband(vR, OUTPUT_DEADBAND);

    double vT = THETA_PID.calculate(theta.getRadians(), entryAngle.getRadians()) * r;
    vT = MathUtil.clamp(vT, -1, 1);
    vT = MathUtil.applyDeadband(vT, OUTPUT_DEADBAND);

    double mag = Math.hypot(vR, vT);
    
    vR *= DriveConstants.maxSpeed;
    vR = R_SLEW_RATE_LIMITER.calculate(vR);
    vT *= DriveConstants.maxSpeed;
    vT = TANGENTIAL_SLEW_RATE_LIMITER.calculate(vT);

    double cos = Math.cos(theta.getRadians());
    double sin = Math.sin(theta.getRadians());
    double xSpeed = vR * cos - vT * sin;
    double ySpeed = vR * sin + vT * cos;

    double rotationalOutput = ROTATION_PID.calculate(robot.getRotation().minus(target.getRotation()).getRadians(),
        0);
    rotationalOutput = MathUtil.clamp(rotationalOutput, -1, 1);
    rotationalOutput = MathUtil.applyDeadband(rotationalOutput, ROTATION_DEADBAND);
    rotationalOutput *= DriveConstants.maxOmega;

    Logger.recordOutput("Dashboard/VT", vT);
    Logger.recordOutput("Dashboard/VR", vR);
    Logger.recordOutput("Dashboard/mag", mag);


    return new ChassisSpeeds(xSpeed, ySpeed, rotationalOutput);
    }

  @Override
  public boolean isAligning() {
    return !isFinished();
  }

  public boolean isFinished() {
    return pointProvider.getRobotPose().getTranslation()
        .getDistance(pointProvider.getTargetPose().getTranslation()) < TRANSLATION_DEADBAND
        && Math.abs(pointProvider.getRobotPose().getRotation()
            .minus(pointProvider.getTargetPose().getRotation()).getRadians()) < ROTATION_DEADBAND;
  }
}
