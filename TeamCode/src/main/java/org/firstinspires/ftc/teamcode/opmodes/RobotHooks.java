package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.PedroConstants;

/** The one place our code gets robot parts other people own. */
public final class RobotHooks {
    private RobotHooks() {
    }

    /** The Pedro 3 Follower (mecanum + Pinpoint + Foresight). Values and tuning: PedroConstants. */
    public static Follower createFollower(HardwareMap hw) {
        return PedroConstants.createFollower(hw);
    }
}
