package frc.robot.subsystems.endeffector;

import frc.robot.subsystems.SubsystemBase;

public class EndEffector extends SubsystemBase<EndEffector.Command> {

    public enum Command {
        DISABLED,
        IDLE,
        INTAKE,
        OUTTAKE,
        HOLD
    }

    private static EndEffector instance;

    public static EndEffector getInstance() {
        if (instance == null) {
            instance = new EndEffector();
            System.out.println("EndEffector initialized.");
        }
        return instance;
    }

    public void handle() {

    }

    public void inputPeriodic() {

    }

    public void outputPeriodic() {

    }
    
}
