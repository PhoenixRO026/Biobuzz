package org.firstinspires.ftc.teamcode.pedro;

import java.util.OptionalDouble;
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

public class Constants {
    // Replace each declaration with its AutoTune Java output, then redeploy.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("motorLF");
        c.backLeftName.set("motorLB");
        c.frontRightName.set("motorRF");
        c.backRightName.set("motorRB");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odo");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        // Unverified centerline offsets from Coman. Run Pinpoint before Foresight.
        c.xPodOffset.set(-0.25310602713757613);
        c.yPodOffset.set(0.41182397857425723);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2906851219889198);
                Controller secondaryTranslationalForward = Controller.proportional(0.10740038532539485);
                Controller primaryTranslationalLateral = Controller.proportional(0.5133476987949751);
                Controller secondaryTranslationalLateral = Controller.proportional(0.18966825780160373);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014196341752195417));
                c.brake.set(Controller.proportionalFeedforward(0.012066890489366103));

                c.headingFeedback.set(Controller.proportional(4.017615904205455));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04042932597598338, 0.006875994566599494));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06805552883179793, 0.042504140815682705));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0028220731844694237, 0.0021070901874695926));

                c.maxAchievableForwardVelocity.set(71.78695392247138);
                c.maxAchievableStrafeVelocity.set(50.90809932269558);
                c.naturalForwardDeceleration.set(29.249704813089913);
                c.naturalStrafeDeceleration.set(78.44518239764041);
            }
    );

    public static Follower createFollower(HardwareMap h) {
        return new Follower(new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                foresightConfig == null ? new ManualOnly() : new Foresight(foresightConfig));
    }
}
