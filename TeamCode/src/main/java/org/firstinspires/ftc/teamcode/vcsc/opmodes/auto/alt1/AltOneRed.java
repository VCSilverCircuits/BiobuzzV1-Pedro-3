package org.firstinspires.ftc.teamcode.vcsc.opmodes.auto.alt1;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.vcsc.opmodes.auto.main.LimelightAuto;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.alliance.AllianceColor;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.alliance.currentAlliance;

@Autonomous(preselectTeleOp = "TeleOpRed")
public class AltOneRed extends AltOneAuto {
    public AltOneRed() {
        currentAlliance.allianceColor = AllianceColor.RED;
    }
}
