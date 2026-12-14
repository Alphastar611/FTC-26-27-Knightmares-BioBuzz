package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Robot-specific PedroPathing constants for Mecanum drive motors, GoBilda Pinpoint
 * odometry pod offsets, and Foresight path-following feedback/feedforward gains.
 */
public class Constants {

    // Mecanum motor names and directions for Autonomous path following.
    // Note: Directions here are opposite TeleOp because PedroPathing uses +X forward,
    // whereas FTC gamepads report negative Y when the stick is pushed forward.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FL");
        c.frontRightName.set("FR");
        c.backLeftName.set("BL");
        c.backRightName.set("BR");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // GoBilda Pinpoint odometry pod type, offsets from robot center (inches), and encoder directions.
    // Also shared by TeleOp's RobotHardware so both periods use identical pod calibration.
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(0.7457625772070697);
        c.yPodOffset.set(-3.676800164650744);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Tuned Foresight trajectory follower gains and physical chassis velocity/deceleration limits
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        // Two-stage proportional position feedback (switches from gentle near-target gain to stronger gain > 2.5")
        Controller primaryTranslationalForward = Controller.proportional(0.3189425499049694);
        Controller secondaryTranslationalForward = Controller.proportional(0.11784074988799524);
        Controller primaryTranslationalLateral = Controller.proportional(0.437851765339136);
        Controller secondaryTranslationalLateral = Controller.proportional(0.16177452767816602);

        c.forwardTranslational.set(
                Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward)
        );
        c.strafeTranslational.set(
                Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral)
        );

        // Coasting, braking, and heading feedback gains
        c.coast.set(Controller.proportionalFeedforward(0.011290603050180358));
        c.brake.set(Controller.proportionalFeedforward(0.009597012592653303));
        c.headingFeedback.set(Controller.proportional(3.8915681563006164));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07225355019234768, 0.006494303909836288));

        // Linear and quadratic braking drag matrices
        c.linearBrakeCoefficients.set(Matrix.diag(0.09380926442247742, 0.0768996307282072));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0023573388344677033, 0.002505770861551796));

        // Empirically measured max chassis speeds (in/s) and natural decelerations (in/s^2)
        c.maxAchievableForwardVelocity.set(83.78487883446718);
        c.maxAchievableStrafeVelocity.set(44.678327654322416);
        c.naturalForwardDeceleration.set(63.050951653078684);
        c.naturalStrafeDeceleration.set(56.139329078110165);
    });

    /** Creates a configured PedroPathing Follower ready for Autonomous path execution. */
    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
