package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Teleops.RedTeleop;
import org.firstinspires.ftc.teamcode.subsystems.RobotConstants;

@Autonomous(name = "BLUE Inner", group = "Autos")
public class BlueInner extends RedTeleop {
    @Override
    protected String[] targetTagId(){
        return new String[]{RobotConstants.TAG_BS, RobotConstants.TAG_BA};
    }
}
