package frc.robot.subsystems;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import static edu.wpi.first.units.Units.Meter;
import java.io.File;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;
import swervelib.SwerveDrive;
import edu.wpi.first.math.util.Units;

public class SwerveSubsystem extends SubsystemBase{

    //General drivetrain setup
    File swerveJsonDirectory = new File(Filesystem.getDeployDirectory(),"swerve");
    SwerveDrive swerveDrive;

    public SwerveSubsystem() {
        
    SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;
    try
    {
        swerveDrive = new SwerveParser(swerveJsonDirectory).createSwerveDrive(Constants.maxSpeed,
        new Pose2d(new Translation2d(Meter.of(1),
                                    Meter.of(4)),
                        Rotation2d.fromDegrees(0)));
    } catch (Exception e)
    {
        throw new RuntimeException(e);
    }
    setupPathPlanner();
    }

//Teleoperated setup
public SwerveDrive getSwerveDrive() {
    return swerveDrive;
}

public Command driveFieldOriented (Supplier<ChassisSpeeds> velocity){
    return run(() -> {
        swerveDrive.driveFieldOriented(velocity.get());
    });
}     


//Autonomus setup
public void setupPathPlanner(){

    RobotConfig config;
    try{
        config = RobotConfig.fromGUISettings();

        final boolean enableFeedForward = true;

        AutoBuilder.configure(
            swerveDrive::getPose, 
            swerveDrive::resetOdometry,
            swerveDrive::getRobotVelocity,
            (speedsRobotRelative, moduleFeedForwards) -> {
                if (enableFeedForward){
                    swerveDrive.drive(
                        speedsRobotRelative,
                        swerveDrive.kinematics.toSwerveModuleStates(speedsRobotRelative),
                        moduleFeedForwards.linearForces()
                    );
                }
                else{
                    swerveDrive.setChassisSpeeds(speedsRobotRelative);
                }
            },
            new PPHolonomicDriveController(
                new PIDConstants(5, 0, 0),
                new PIDConstants(5, 0, 0)
            ),
            config, () -> {
                var alliance = DriverStation.getAlliance();
                if (alliance.isPresent()){
                    return alliance.get() == DriverStation.Alliance.Red;
                }
                return false;
            },
            swerveDrive
        );
    }   catch (Exception e){
        e.printStackTrace();
    }

}

/** 
*@param pathName
*@return {@link AutoBuilder#followPath(PathPlannerPath)}
*/
public Command getAutonomousCommand(String pathName){
    return new PathPlannerAuto(pathName);
}

}