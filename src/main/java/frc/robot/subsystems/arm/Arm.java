package frc.robot.subsystems.arm;

import frc.robot.subsystems.SubsystemBase;

public class Arm extends SubsystemBase<Arm.Command> {
    public enum Command {
        DISABLED,
        IDLE,
        HOMING,
        GO_TO_POSITION,
        MANUAL
    }

    private enum Homing {
        SEEKING,
        SETTLED
    }

    private enum Travel {
        MOVING,
        HOLDING
    }

    private Arm() {
        super("Arm");
    }
}
