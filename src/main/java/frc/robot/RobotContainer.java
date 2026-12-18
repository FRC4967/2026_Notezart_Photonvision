package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import frc.robot.Constants.ButtonMap;
import frc.robot.commands.DefaultIntakeCommand;
import frc.robot.commands.DefaultLightCommand;
import frc.robot.commands.DefaultSwerveCommand;
import frc.robot.commands.GyroResetCommand;

import frc.robot.commands.ResetQuestPose;
import frc.robot.subsystems.CompliantWheelsSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.vision.VisionField;
import frc.robot.vision.CombinedField;
import frc.robot.subsystems.LightSubsystem;

public class RobotContainer {
  private final SwerveSubsystem swerveSubsystem = new SwerveSubsystem();
  private final VisionField aprilTagSubsystem = new VisionField();
  private final CombinedField aprilometry = new CombinedField(aprilTagSubsystem, swerveSubsystem);
  private final ShooterSubsystem shooterSubsystem = new ShooterSubsystem();
  private final IntakeSubsystem intakeSubsystem = new IntakeSubsystem();
  private final CompliantWheelsSubsystem compliantWheelsSubsystem = new CompliantWheelsSubsystem();
  // private final PhotonVision photonVision = new PhotonVision();
  private final CommandJoystick driverJoystick = new CommandJoystick(ButtonMap.DRIVER_JOYSTICK_ID);
  private final LightSubsystem lightSubsystem = new LightSubsystem();


  public RobotContainer() { 
    // Configure the trigger bindings

    swerveSubsystem.setDefaultCommand(new DefaultSwerveCommand(
    swerveSubsystem,
    // photonVision,
    () -> driverJoystick.getRawAxis(ButtonMap.JOYSTICK_Y_AXIS),
    () -> driverJoystick.getRawAxis(ButtonMap.JOYSTICK_X_AXIS),
    () -> driverJoystick.getRawAxis(ButtonMap.JOYSTICK_Z_AXIS),
    () -> driverJoystick.getHID().getRawButton(ButtonMap.RESET_POSE)
    ));
  
    intakeSubsystem.setDefaultCommand(new DefaultIntakeCommand(
    intakeSubsystem, 
    () -> driverJoystick.getHID().getRawButton(ButtonMap.INTAKE_BUTTON), 
    () -> driverJoystick.getHID().getRawButton(ButtonMap.FORCE_INTAKE_OUT_BUTTON)
    ));
    
    lightSubsystem.setDefaultCommand(new DefaultLightCommand(
    lightSubsystem, 
    intakeSubsystem,
    compliantWheelsSubsystem,
    () -> driverJoystick.getHID().getRawButton(ButtonMap.NO_SOURCE_LIGHTS)
    ));

    configureBindings();
  }

  private void configureBindings() {

    driverJoystick.button(ButtonMap.RESET_GYRO_BUTTON).onTrue(new GyroResetCommand(swerveSubsystem));
    // driverJoystick.button(ButtonMap.RESET_ODOMETRY_BUTTON).onTrue(new OdometryResetCommand(aprilometry, swerveSubsystem));
    driverJoystick.button(ButtonMap.RESET_ODOMETRY_BUTTON).onTrue(new ResetQuestPose(swerveSubsystem));
  }

  public Command getAutonomousCommand() {
    return new Command() {
      
    };
  
  }

  public void autonomousInit() {
  }

  public void teleopInit() {
    swerveSubsystem.setTeleopCurrentLimits();
    shooterSubsystem.setDefaultAngularPID();
    aprilometry.setOdometryCorrection(true);
  }
}

