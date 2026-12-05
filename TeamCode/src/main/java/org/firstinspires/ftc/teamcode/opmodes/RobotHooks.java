package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/** The one place our code builds robot parts that other subsystems own. */
public final class RobotHooks {
    private RobotHooks() {
    }

    /**
     * The Pedro 3 follower: Pedro's mecanum drive and Pinpoint localizer with the Foresight
     * algorithm, all configured (and tuned) in {@link Constants}.
     */
    public static Follower createFollower(HardwareMap hardwareMap) {
        return Constants.create(hardwareMap);
    }
}
