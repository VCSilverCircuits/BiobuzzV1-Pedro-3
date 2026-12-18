package org.firstinspires.ftc.teamcode.vcsc.opmodes.auto.main;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.vcsc.subsystems.alliance.AllianceColor;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.alliance.currentAlliance;

@Autonomous(preselectTeleOp = "TeleOpRed")
public class AutoRed extends LimelightAuto {
    public AutoRed() {
        currentAlliance.allianceColor = AllianceColor.RED;
    }
}
