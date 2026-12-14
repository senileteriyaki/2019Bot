package frc.robot.subsystems.arm;

import static frc.robot.subsystems.arm.ArmConstants.*;

import frc.robot.devices.controller.OI;
import frc.robot.util.Controls;

public class ArmControls extends Controls {
    private Arm arm;

    public ArmControls(Arm arm) {
        this.arm = arm;
    }


}
