package org.firstinspires.ftc.teamcode.vcsc.opmodes.auto.alt2;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.vcsc.opmodes.auto.main.LimelightAuto;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.alliance.AllianceColor;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.alliance.currentAlliance;

@Autonomous(preselectTeleOp = "TeleOpBlue")
public class Alt2Blue extends Alt2Auto {
    public Alt2Blue() {
        currentAlliance.allianceColor = AllianceColor.BLUE;
    }
}
