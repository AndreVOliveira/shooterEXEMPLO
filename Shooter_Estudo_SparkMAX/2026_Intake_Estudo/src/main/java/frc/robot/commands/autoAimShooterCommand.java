package frc.robot.commands;

    import edu.wpi.first.wpilibj2.command.Command;
    import frc.robot.subsystems.Shooter;

public class autoAimShooterCommand extends Command{
    Shooter shooter =  new Shooter();

    public autoAimShooterCommand(Shooter shooter){
        this.shooter = shooter;
        addRequirements(shooter);
    }


    
    public void execute(){
        shooter.autoAimShooter();
    }

    public boolean isFinished(){
        return false;
    }

}
