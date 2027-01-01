package org.technodot.ftc.twentysix.tests;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.OctoQuadConfig;
import com.pedropathing.revhub.localizers.OctoQuadLocalizer;
import com.pedropathing.tuning.autotune.Display.FourWheelBot.Wheel;
import com.pedropathing.tuning.autotune.Display;
import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.pedropathing.utils.Angle;
import com.pedropathing.utils.Control;
import com.pedropathing.utils.Utils;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.function.Function;

import static com.pedropathing.utils.Utils.linearFit;
import static com.pedropathing.utils.Utils.quadraticFit;

/**
 * PedroPathing web tuners adapted from Pedro-Pathing/Quickstart (see LICENSE).
 * https://github.com/Pedro-Pathing/Quickstart/tree/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures
 *
 * Foresight uses the defaults below until a tuner replaces them for this session.
 * Save the generated configuration snippets before restarting the app.
 */
public final class Tuning {
    private Tuning() {}

    // Match DeviceDrive until the Mecanum procedure supplies measured directions.
    private static volatile MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("motorFrontLeft");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightName.set("motorFrontRight");
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftName.set("motorBackLeft");
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightName.set("motorBackRight");
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    private static volatile OctoQuadConfig localizerConfig = new OctoQuadConfig(c -> {
        c.name.set("octoquad");
        c.xPodPort.set(2);
        c.yPodPort.set(3);
        c.xPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
        c.yPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
        c.encoderResolutionUnit.set(DistanceUnit.INCH);
        c.ticksPerUnit.set(336.877962768);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.MM);
        c.xPodOffset.set(-64.129);
        c.yPodOffset.set(-141.912);
        c.i2cRecoveryMode.set(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);
        c.headingScalar.set(1.0129368);
    });

    private static Drivetrain drivetrain(HardwareMap map) {
        return new Mecanum(map, drivetrainConfig);
    }

    @Tuner
    public static Procedure mecanum() {
        return new MecanumTuner();
    }

    @Tuner
    public static Procedure octoQuad() {
        return new OctoQuadTuner(Tuning::drivetrain);
    }

    @Tuner
    public static Procedure foresight() {
        return new ForesightTuner(map -> new OctoQuadLocalizer(map, localizerConfig), Tuning::drivetrain);
    }

    enum Direction {
        @DisplayName("Forward") FORWARD,
        @DisplayName("Reversed") REVERSE
    }

    public static class MecanumTuner extends Procedure {
        public MecanumTuner() {
            super("Mecanum Tuner", "A procedure to find the directions of mecanum wheels.");
        }

        @Override
        public void run() throws InterruptedException {
            Inputs motorNames = inputs("Mecanum Motor Names", "Enter the names in HardwareMap of your drivetrain motors.");
            Inputs.Field<String> frontLeftName = motorNames.s("Front Left Name").withDefault("motorFrontLeft");
            Inputs.Field<String> frontRightName = motorNames.s("Front Right Name").withDefault("motorFrontRight");
            Inputs.Field<String> backLeftName = motorNames.s("Back Left Name").withDefault("motorBackLeft");
            Inputs.Field<String> backRightName = motorNames.s("Back Right Name").withDefault("motorBackRight");
            awaitInputs(motorNames);

            confirmation("Motor Directions", "Each drivetrain motor will spin, one at a time. After each one, you will enter whether it spun forward or reversed. You may use the interactive diagram to see which wheel should be spinning and which direction is forward.");

            Direction frontLeftDirection = testMotor(Wheel.FRONT_LEFT, "Front Left", frontLeftName.get());
            Direction frontRightDirection = testMotor(Wheel.FRONT_RIGHT, "Front Right", frontRightName.get());
            Direction backLeftDirection = testMotor(Wheel.BACK_LEFT, "Back Left", backLeftName.get());
            Direction backRightDirection = testMotor(Wheel.BACK_RIGHT, "Back Right", backRightName.get());

            drivetrainConfig = new MecanumConfig(c -> {
                c.frontLeftName.set(frontLeftName.get());
                c.frontLeftDirection.set(DcMotorSimple.Direction.valueOf(frontLeftDirection.name()));
                c.frontRightName.set(frontRightName.get());
                c.frontRightDirection.set(DcMotorSimple.Direction.valueOf(frontRightDirection.name()));
                c.backLeftName.set(backLeftName.get());
                c.backLeftDirection.set(DcMotorSimple.Direction.valueOf(backLeftDirection.name()));
                c.backRightName.set(backRightName.get());
                c.backRightDirection.set(DcMotorSimple.Direction.valueOf(backRightDirection.name()));
            });

            result("frontLeftName", frontLeftName.get());
            result("frontRightName", frontRightName.get());
            result("backLeftName", backLeftName.get());
            result("backRightName", backRightName.get());
            result("frontLeftDirection", frontLeftDirection);
            result("frontRightDirection", frontRightDirection);
            result("backLeftDirection", backLeftDirection);
            result("backRightDirection", backRightDirection);

            code(Language.JAVA, "public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {\n" +
                    "    c.frontLeftName.set(\"" + frontLeftName.get() + "\");\n" +
                    "    c.frontRightName.set(\"" + frontRightName.get() + "\");\n" +
                    "    c.backLeftName.set(\"" + backLeftName.get() + "\");\n" +
                    "    c.backRightName.set(\"" + backRightName.get() + "\");\n" +
                    "    c.frontLeftDirection.set(DcMotorSimple.Direction." + frontLeftDirection + ");\n" +
                    "    c.frontRightDirection.set(DcMotorSimple.Direction." + frontRightDirection + ");\n" +
                    "    c.backLeftDirection.set(DcMotorSimple.Direction." + backLeftDirection + ");\n" +
                    "    c.backRightDirection.set(DcMotorSimple.Direction." + backRightDirection + ");\n" +
                    "});");
        }

        private Direction testMotor(Wheel wheel, String displayName, String hardwareName) throws InterruptedException {
            final boolean[] correctMotor = new boolean[1];
            final Direction[] direction = new Direction[1];

            withDisplay(Display.fourWheelBot(wheel, false), () -> {
                runOpMode(new SpinMotor(displayName, hardwareName));

                Inputs inputs = inputs(displayName, "Determine the " + displayName.toLowerCase() + " motor direction.");
                Inputs.Field<Boolean> correctMotorField = inputs.b("Did the " + displayName.toLowerCase() + " motor spin?").withDefault(true);
                Inputs.Field<Direction> directionField = inputs.e("Which way did the motor spin?", Direction.class);
                awaitInputs(inputs);

                correctMotor[0] = correctMotorField.get();
                direction[0] = directionField.get();
            });

            if (!correctMotor[0])
                abort("The wrong motor spun. Check that your motors are plugged into the correct ports, and that they are configured correctly. Then, try again.");

            return direction[0];
        }
    }

    private static class SpinMotor extends TuningOpMode<Void> {
        private final String name;

        public SpinMotor(String displayName, String hardwareName) {
            super(displayName, "The " + displayName.toLowerCase() + " motor will spin. The interactive diagram shows which way is forward. Click stop when you know if it is spinning forward or reversed.", true);
            this.name = hardwareName;
        }

        @SuppressWarnings("StatementWithEmptyBody")
        @Override
        protected Void runTuningOpMode() {
            DcMotor motor = hardwareMap.dcMotor.get(name);
            waitForStart();
            motor.setPower(0.5);
            while (opModeIsActive()) {
            }
            motor.setPower(0);
            return null;
        }
    }

    public static class OctoQuadTuner extends Procedure {
        enum PodType {
            SWING_ARM,
            FOUR_BAR,
            CUSTOM
        }

        public static double SWING_ARM = 336.877962768;
        public static double FOUR_BAR = 505.316944406;

        Function<HardwareMap, Drivetrain> drivetrainFunction;

        public OctoQuadTuner() {
            super("OctoQuad Tuner", "A procedure for tuning the OctoQuad localizer.");
        }

        public OctoQuadTuner(Function<HardwareMap, Drivetrain> drivetrainFunction) {
            this();
            this.drivetrainFunction = drivetrainFunction;
        }

        @Override
        public void run() throws InterruptedException {
            Inputs inputs = inputs("Setup", "Set OctoQuad HardwareMap Name and Odometry Pod Type");
            Inputs.Field<String> octoquadName = inputs.s("HardwareMap Name").withDefault("octoquad");
            Inputs.Field<Integer> xPort = inputs.i("Forward Pod Port").withDefault(localizerConfig.xPodPort.get());
            Inputs.Field<Integer> yPort = inputs.i("Strafe Pod Port").withDefault(localizerConfig.yPodPort.get());
            Inputs.Field<OctoQuadTuner.PodType> podType = inputs.e("Odometry Pod Type", OctoQuadTuner.PodType.class).withDefault(OctoQuadTuner.PodType.SWING_ARM);
            Inputs.Field<OctoQuad.I2cRecoveryMode> recoveryMode = inputs.e("Recovery Mode", OctoQuad.I2cRecoveryMode.class).withDefault(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);
            awaitInputs(inputs);

            double customPodScalar = 0;

            Inputs inputsHeadingScalar = inputs("Custom Scalar Identification Turns", "Set the number of times you will turn your robot.");
            Inputs.Field<Integer> turns = inputsHeadingScalar.i("Turns").withDefault(10);
            awaitInputs(inputsHeadingScalar);
            double headingScalar = runOpMode(new OctoQuadHeadingScalar(octoquadName.get(), turns.get(), xPort.get(), yPort.get()));

            if (!Double.isFinite(headingScalar) || headingScalar <= 0) {
                abort("Invalid heading scalar. Repeat the heading turns.");
            }
            if (podType.get() == PodType.CUSTOM) {
                Inputs inputsCustom = inputs("Custom Scalar Identification Push Distance", "Set the distance you will push your robot forward in inches");
                Inputs.Field<Double> distance = inputsCustom.d("Distance").withDefault(48.0);
                awaitInputs(inputsCustom);
                customPodScalar = runOpMode(new OctoQuadCustomPodScalar(distance.get(), octoquadName.get(), xPort.get(), yPort.get()));
                if (!Double.isFinite(customPodScalar) || customPodScalar <= 0) {
                    abort("Invalid pod resolution. Repeat the forward push.");
                }
            }

            boolean forwardPodReversed = runOpMode(new OctoQuadForwardDirection(octoquadName.get(), podType.get(), customPodScalar, headingScalar, xPort.get(), yPort.get()));
            boolean strafePodReversed = runOpMode(new OctoQuadStrafeDirection(octoquadName.get(), podType.get(), customPodScalar, headingScalar, xPort.get(), yPort.get()));

            boolean automaticOffsets = false;
            if (drivetrainFunction != null) {
                Inputs inputsOffsets = inputs("Offsets Method", "Spin the robot automatically or rotate it by hand");
                Inputs.Field<AutoOffsets.Method> offsetsMethod = inputsOffsets.e("Method", AutoOffsets.Method.class).withDefault(AutoOffsets.Method.AUTOMATIC);
                awaitInputs(inputsOffsets);
                automaticOffsets = offsetsMethod.get() == AutoOffsets.Method.AUTOMATIC;
            }

            OctoQuadConfig config = offsetsConfig(octoquadName.get(), podType.get(), customPodScalar, forwardPodReversed, strafePodReversed, headingScalar, xPort.get(), yPort.get());
            config.i2cRecoveryMode.set(recoveryMode.get());
            Function<HardwareMap, Localizer> localizer = map -> new OctoQuadLocalizer(map, config);
            List<Double> offsets;
            if (automaticOffsets) {
                Vector2D center = runOpMode(new AutoOffsets(localizer, drivetrainFunction));
                offsets = Arrays.asList(-center.y(), -center.x());
            } else {
                offsets = runOpMode(new OctoQuadOffsets(localizer));
            }

            if (!Double.isFinite(offsets.get(0)) || !Double.isFinite(offsets.get(1))) {
                abort("Unable to measure pod offsets. Repeat the rotation.");
            }
            config.xPodOffset.set(offsets.get(0));
            config.yPodOffset.set(offsets.get(1));
            localizerConfig = config;

            result("name", octoquadName.get());
            result("headingScalar", headingScalar);

            if (podType.get() == PodType.CUSTOM) {
                result("podType", "Custom");
                result("ticksPerUnit", customPodScalar);
            } else {
                result("podType", podType.get() == PodType.SWING_ARM ? SWING_ARM : FOUR_BAR);
            }

            result("xPodDirection", forwardPodReversed ? OctoQuad.EncoderDirection.REVERSE : OctoQuad.EncoderDirection.FORWARD);
            result("yPodDirection", strafePodReversed ? OctoQuad.EncoderDirection.REVERSE : OctoQuad.EncoderDirection.FORWARD);
            result("xPodOffset", offsets.get(0));
            result("yPodOffset", offsets.get(1));

            code(Language.JAVA,"public static OctoQuadConfig localizerConfig = new OctoQuadConfig(c -> {\n" +
                    "    c.name.set(\"" + octoquadName.get() + "\");\n" +
                    "    c.xPodPort.set(" + xPort.get() + ");\n" +
                    "    c.yPodPort.set(" + yPort.get() + ");\n" +
                    (podType.get() == PodType.CUSTOM ? "    c.ticksPerUnit.set(" + customPodScalar + ");\n" : "    c.ticksPerUnit.set(" + (podType.get() == OctoQuadTuner.PodType.SWING_ARM ? SWING_ARM : FOUR_BAR) + ");\n") +
                    "    c.xPodOffset.set(" + offsets.get(0) + ");\n" +
                    "    c.yPodOffset.set(" + offsets.get(1) + ");\n" +
                    "    c.xPodDirection.set(" + (forwardPodReversed ? "OctoQuad.EncoderDirection.REVERSE" : "OctoQuad.EncoderDirection.FORWARD") + ");\n" +
                    "    c.yPodDirection.set(" + (strafePodReversed ? "OctoQuad.EncoderDirection.REVERSE" : "OctoQuad.EncoderDirection.FORWARD") + ");\n" +
                    "    c.globalDistanceUnit.set(DistanceUnit.INCH);\n" +
                    "    c.offsetUnits.set(DistanceUnit.INCH);\n" +
                    "    c.i2cRecoveryMode.set(OctoQuad.I2cRecoveryMode." + recoveryMode.get() + ");\n" +
                    "    c.headingScalar.set(" + headingScalar + ");\n" +
                    "});");
        }

        static OctoQuadConfig offsetsConfig(String name, PodType podType, double customPodScalar, boolean forwardPodReversed, boolean strafePodReversed, double headingScalar,
                                                                 int xPodPort, int yPodPort) {
            return new OctoQuadConfig(c -> {
                c.name.set(name);
                c.xPodPort.set(xPodPort);
                c.yPodPort.set(yPodPort);
                c.xPodDirection.set(forwardPodReversed ? OctoQuad.EncoderDirection.REVERSE : OctoQuad.EncoderDirection.FORWARD);
                c.yPodDirection.set(strafePodReversed ? OctoQuad.EncoderDirection.REVERSE : OctoQuad.EncoderDirection.FORWARD);
                c.encoderResolutionUnit.set(DistanceUnit.INCH);
                if (podType == PodType.CUSTOM) {
                    c.ticksPerUnit.set(customPodScalar);
                } else {
                    c.ticksPerUnit.set(podType == PodType.SWING_ARM ? SWING_ARM : FOUR_BAR);
                }
                c.xPodOffset.set(0.0);
                c.yPodOffset.set(0.0);
                c.headingScalar.set(headingScalar);
            });
        }
    }

    private static class OctoQuadHeadingScalar extends TuningOpMode<Double> {
        String name;
        int turns;
        double totalHeading = 0;
        double prevHeading = 0;
        int xPodPort;
        int yPodPort;

        public OctoQuadHeadingScalar(String name, int turns, int xPodPort, int yPodPort) {
            super("Heading Scalar Identification",
                    "Determines the scalar for the custom pods of the OctoQuad localizer. \n"
                            + "Turn your robot " + turns * 360 + " degrees exactly ("+ turns + " times) exactly and then stop the OpMode.",
                    true);
            this.name = name;
            this.turns = turns;
            this.xPodPort = xPodPort;
            this.yPodPort = yPodPort;
        }

        @Override
        protected Double runTuningOpMode() throws InterruptedException {
            OctoQuadConfig config = new OctoQuadConfig(c -> {
                c.name.set(name);
                c.xPodPort.set(xPodPort);
                c.yPodPort.set(yPodPort);
                c.ticksPerUnit.set(1.0);
                c.xPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
                c.yPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
                c.xPodOffset.set(0.0);
                c.yPodOffset.set(0.0);
            });

            OctoQuadLocalizer localizer = new OctoQuadLocalizer(hardwareMap, config);
            localizer.setPose(new Pose(0, 0));
            localizer.update();
            waitForStart();
            while (!isStopRequested()) {
                localizer.update();

                if (localizer.pose().x() != Pose.zero().x() || localizer.pose().y() != Pose.zero().y() || localizer.pose().heading() != Pose.zero().heading()) {
                    double currentHeading = localizer.pose().heading();
                    totalHeading += Angle.normalizeSigned(currentHeading - prevHeading);
                    prevHeading = currentHeading;
                }
            }
            return Math.abs((turns * Math.PI * 2 / totalHeading));
        }
    }

    private static class OctoQuadCustomPodScalar extends TuningOpMode<Double> {
        String name;
        double distance;
        int xPodPort, yPodPort;

        public OctoQuadCustomPodScalar(Double distance, String name, int xPodPort, int yPodPort) {
            super("Custom Scalar Identification",
                    "Determines the scalar for the custom pods of the OctoQuad localizer. \n"
                            + "Push your robot forward " + distance + " inches exactly and then stop the Opmode",
                    true);
            this.name = name;
            this.distance = distance;
            this.xPodPort = xPodPort;
            this.yPodPort = yPodPort;
        }

        @Override
        protected Double runTuningOpMode() {
            OctoQuadConfig config = new OctoQuadConfig(c -> {
                c.name.set(name);
                c.xPodPort.set(xPodPort);
                c.yPodPort.set(yPodPort);
                c.ticksPerUnit.set(1.0);
                c.xPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
                c.yPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
                c.xPodOffset.set(0.0);
                c.yPodOffset.set(0.0);
            });
            OctoQuadLocalizer localizer = new OctoQuadLocalizer(hardwareMap, config);
            localizer.setPose(new Pose(0, 0));
            waitForStart();

            double startTicks = localizer.octoQuad.readAllEncoderData().positions[xPodPort];
            double lastLastTicksPerInch = 0;
            double lastTicksPerInch = 0;

            while (!isStopRequested()) {
                localizer.update();

                double pos = localizer.octoQuad.readAllEncoderData().positions[xPodPort];
                lastLastTicksPerInch = lastTicksPerInch;
                lastTicksPerInch = Math.abs(pos - startTicks) / distance;
            }

            return lastLastTicksPerInch;
        }
    }

    private static class OctoQuadForwardDirection extends TuningOpMode<Boolean> {
        String name;
        OctoQuadTuner.PodType podType;
        double customPodScalar;
        double headingScalar;
        int xPodPort, yPodPort;

        public OctoQuadForwardDirection(String name, OctoQuadTuner.PodType podType, double customPodScalar, double headingScalar,
                                        int xPodPort, int yPodPort) {
            super("Forward Direction Identification",
                    "Determines if your forward pod needs to be reversed. \n"
                            + "Push your robot forward and then stop the Opmode",
                    true);
            this.name = name;
            this.podType = podType;
            this.customPodScalar = customPodScalar;
            this.headingScalar = headingScalar;
            this.xPodPort = xPodPort;
            this.yPodPort = yPodPort;
        }

        @Override
        protected Boolean runTuningOpMode() {
            OctoQuadConfig config = new OctoQuadConfig(c -> {
                c.name.set(name);
                c.xPodPort.set(xPodPort);
                c.yPodPort.set(yPodPort);
                c.xPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
                c.yPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
                c.xPodOffset.set(0.0);
                c.yPodOffset.set(0.0);
                c.headingScalar.set(headingScalar);
                if (podType == OctoQuadTuner.PodType.CUSTOM) {
                    c.ticksPerUnit.set(customPodScalar);
                } else {
                    c.ticksPerUnit.set(podType == OctoQuadTuner.PodType.SWING_ARM ? OctoQuadTuner.SWING_ARM : OctoQuadTuner.FOUR_BAR);
                }
            });
            OctoQuadLocalizer localizer = new OctoQuadLocalizer(hardwareMap, config);
            localizer.setPose(new Pose(0, 0));
            waitForStart();
            double x = 0;
            while (!isStopRequested()) {
                localizer.update();
                if (!isStopRequested()) {
                    x = localizer.pose().x();
                }
            }

            if (Math.abs(x) < 5) {
                throw new IllegalStateException("Push the robot forward at least 5 inches (" + x + " in).");
            }

            return x < 0;
        }
    }

    private static class OctoQuadStrafeDirection extends TuningOpMode<Boolean> {
        String name;
        OctoQuadTuner.PodType podType;
        double customPodScalar;
        double headingScalar;
        int xPodPort, yPodPort;

        public OctoQuadStrafeDirection(String name, OctoQuadTuner.PodType podType, double customPodScalar, double headingScalar,
                                       int xPodPort, int yPodPort) {
            super("Strafe Direction Identification",
                    "Determines if your strafe pod needs to be reversed. \n"
                            + "Push your robot to the left and then stop the Opmode",
                    true);
            this.name = name;
            this.podType = podType;
            this.customPodScalar = customPodScalar;
            this.headingScalar = headingScalar;
            this.xPodPort = xPodPort;
            this.yPodPort = yPodPort;
        }

        @Override
        protected Boolean runTuningOpMode() {
            OctoQuadConfig config = new OctoQuadConfig(c -> {
                c.name.set(name);
                c.xPodPort.set(xPodPort);
                c.yPodPort.set(yPodPort);
                c.xPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
                c.yPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
                c.xPodOffset.set(0.0);
                c.yPodOffset.set(0.0);
                c.headingScalar.set(headingScalar);

                if (podType == OctoQuadTuner.PodType.CUSTOM) {
                    c.ticksPerUnit.set(customPodScalar);
                } else {
                    c.ticksPerUnit.set(podType == OctoQuadTuner.PodType.SWING_ARM ? OctoQuadTuner.SWING_ARM : OctoQuadTuner.FOUR_BAR);
                }
            });
            OctoQuadLocalizer localizer = new OctoQuadLocalizer(hardwareMap, config);
            localizer.setPose(new Pose(0, 0));
            waitForStart();
            double y = 0;
            while (!isStopRequested()) {
                localizer.update();
                if (!isStopRequested()) {
                    y = localizer.pose().y();
                }
            }

            if (Math.abs(y) < 5) {
                throw new IllegalStateException("Push the robot left at least 5 inches (" + y + " in).");
            }

            return y < 0;
        }
    }

    private static class OctoQuadOffsets extends TuningOpMode<List<Double>> {
        Function<HardwareMap, Localizer> localizerFunction;

        public OctoQuadOffsets(Function<HardwareMap, Localizer> localizerFunction) {
            super("OctoQuadOffsets Identification",
                    "Automatically identifies the offsets for your OctoQuad localizer. \n"
                            + "Spin your robot in place 180 degrees counterclockwise and then stop the Opmode",
                    true);
            this.localizerFunction = localizerFunction;
        }

        @Override
        protected List<Double> runTuningOpMode() {
            Localizer localizer = localizerFunction.apply(hardwareMap);
            localizer.setPose(new Pose(0, 0));
            localizer.update();

            waitForStart();

            Pose position = Pose.zero();
            while (!isStopRequested()) {
                localizer.update();
                if (!isStopRequested()) {
                    position = localizer.pose();
                }
                telemetry.addData("heading", localizer.pose().heading());
                telemetry.update();
            }

            Vector2D offset = AutoOffsets.turnOffset(position);
            return Arrays.asList(offset.y(), offset.x());
        }
    }

    private static class AutoOffsets extends TuningOpMode<Vector2D> {
        enum Method {
            MANUAL,
            AUTOMATIC
        }

        public static double POWER = 0.5;
        public static double RUNTIME = 5;

        Function<HardwareMap, Localizer> localizerFunction;
        Function<HardwareMap, Drivetrain> drivetrainFunction;
        private final ElapsedTime timer = new ElapsedTime();

        AutoOffsets(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction) {
            super("Automatic Offsets Identification",
                    "Automatically identifies the offsets by spinning your robot in place for " + RUNTIME + " seconds.\n"
                            + "Make sure the robot has room to turn.",
                    true);
            this.localizerFunction = localizerFunction;
            this.drivetrainFunction = drivetrainFunction;
        }

        @Override
        protected Vector2D runTuningOpMode() throws InterruptedException {
            Localizer localizer = localizerFunction.apply(hardwareMap);
            Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);
            localizer.setPose(Pose.zero());
            localizer.update();

            Thread.sleep(1000);
            waitForStart();
            zeroPose(localizer);

            List<Vector2D> points = new ArrayList<>();
            double totalHeading = 0;
            double prevHeading = localizer.pose().heading();
            timer.reset();
            try {
                while (!isStopRequested() && timer.seconds() < RUNTIME) {
                    drivetrain.drive(new DrivePowers(0, 0, POWER), true);
                    localizer.update();
                    if (!isStopRequested()) {
                        Pose pose = localizer.pose();
                        points.add(pose.toVector2D());
                        totalHeading += Angle.normalizeSigned(pose.heading() - prevHeading);
                        prevHeading = pose.heading();
                    }

                    telemetry.addData("samples", points.size());
                    telemetry.addData("turned", Math.toDegrees(totalHeading));
                    telemetry.update();
                }
            } finally {
                drivetrain.stop();
            }

            return center(points, totalHeading);
        }

        private static void zeroPose(Localizer localizer) {
            localizer.setPose(Pose.zero());
            long start = System.nanoTime();
            do {
                localizer.update();
            } while ((Math.abs(localizer.pose().x()) > 0.5
                    || Math.abs(localizer.pose().y()) > 0.5
                    || Math.abs(localizer.pose().heading()) > 0.05)
                    && System.nanoTime() - start < 100_000_000L);
        }

        static Vector2D center(List<Vector2D> points, double totalHeading) {
            if (Double.isNaN(totalHeading) || Math.abs(totalHeading) < 2 * Math.PI) {
                throw new IllegalStateException("Robot turned less than one rotation, increase POWER.");
            }
            if (points.size() < 50) {
                throw new IllegalStateException("Only " + points.size() + " samples recorded, let the robot finish spinning.");
            }
            double[] circle = fitCircle(points);
            if (circle[2] > 24) {
                throw new IllegalStateException("Offset over 24 inches, check pod directions.");
            }
            if (Double.isNaN(circle[2]) || circle[3] > 0.5) {
                throw new IllegalStateException("Robot didn't spin in place, try lower POWER.");
            }
            return Vector2D.cartesian(circle[0], circle[1]);
        }

        private static double[] fitCircle(List<Vector2D> points) {
            int n = points.size();
            double meanX = 0, meanY = 0;
            for (Vector2D p : points) {
                meanX += p.x();
                meanY += p.y();
            }
            meanX /= n;
            meanY /= n;

            double suu = 0, suv = 0, svv = 0, su = 0, sv = 0;
            for (Vector2D p : points) {
                double u = p.x() - meanX, v = p.y() - meanY, r = u * u + v * v;
                suu += u * u;
                suv += u * v;
                svv += v * v;
                su += u * r;
                sv += v * r;
            }
            double det = 2 * (suu * svv - suv * suv);
            double uc = (su * svv - sv * suv) / det;
            double vc = (sv * suu - su * suv) / det;
            double radius = Math.sqrt(uc * uc + vc * vc + (suu + svv) / n);

            double sum = 0;
            for (Vector2D p : points) {
                double residual = Math.hypot(p.x() - meanX - uc, p.y() - meanY - vc) - radius;
                sum += residual * residual;
            }
            return new double[]{meanX + uc, meanY + vc, radius, Math.sqrt(sum / n)};
        }

        static Vector2D turnOffset(Pose position) {
            double heading = Angle.normalizeSigned(position.heading());
            if (Double.isNaN(heading) || Math.abs(heading) < Math.PI / 2) {
                throw new IllegalStateException("Turn about 180 degrees, only turned " + Math.round(Math.toDegrees(heading)) + ".");
            }
            double c = Math.cos(heading);
            double s = Math.sin(heading);
            double k = (c - 1) * (c - 1) + s * s;
            return Vector2D.cartesian(((c - 1) * position.x() + s * position.y()) / k, (-s * position.x() + (c - 1) * position.y()) / k);
        }
    }

    public static class ForesightTuner extends Procedure {
        private static final double MAX_HEADING_KP = 5;
        private static final double MAX_TRANSLATIONAL_KP = 3;

        Function<HardwareMap, Localizer> localizerFunction;
        Function<HardwareMap, Drivetrain> drivetrainFunction;

        public ForesightTuner(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction) {
            super("Foresight Tuner", "A procedure for tuning the Foresight Algorithm.");
            this.localizerFunction = localizerFunction;
            this.drivetrainFunction = drivetrainFunction;
        }

        @Override
        public void run() throws InterruptedException {
            List<Double> headingBraking = step(new HeadingBraking(localizerFunction, drivetrainFunction));
            if (headingBraking.size() < 2) abort("Heading Braking stopped before it finished. Run the tuner again.");
            double heading = step(new HeadingTuner(localizerFunction, drivetrainFunction));

            heading = measured("Heading Tuner", "heading kP", heading, MAX_HEADING_KP);
            double headingLinear = measured("Heading Braking", "the linear coefficient", headingBraking.get(0), false);
            double headingQuadratic = measured("Heading Braking", "the quadratic coefficient", headingBraking.get(1), false);

            Inputs distanceInput = inputs("Distance", "The distance to drive in inches for the Max Achievable Forward and Strafe Identifiers");
            Inputs.Field<Double> distance = distanceInput.d("Distance").withDefault(48.0);
            awaitInputs(distanceInput);

            double forwardVelocity = step(new ForwardVelocity(localizerFunction, drivetrainFunction, distance.get()));
            double strafeVelocity = step(new StrafeVelocity(localizerFunction, drivetrainFunction, headingLinear, headingQuadratic, heading, distance.get()));

            measured("Max Forward Velocity", "the max forward velocity", forwardVelocity, true);
            measured("Max Strafe Velocity", "the max strafe velocity", strafeVelocity, true);

            Inputs velocityInput = inputs("Velocity", "The velocity to drive to in inches for the Max Achievable Forward and Strafe Deceleration Identifiers");
            Inputs.Field<Double> velocity = velocityInput.d("Velocity").withDefault(30.0);
            awaitInputs(velocityInput);

            double forwardDeceleration = step(new ForwardDeceleration(localizerFunction, drivetrainFunction, Math.min(velocity.get(), 0.8 * forwardVelocity)));
            double strafeDeceleration = step(new StrafeDeceleration(localizerFunction, drivetrainFunction, headingLinear, headingQuadratic, heading, Math.min(velocity.get(), 0.8 * strafeVelocity)));

            Inputs distanceBrakingInput = inputs("Distance", "The distance to drive in inches for the Forward and Strafe Braking Identifiers. Distance must be at least 15 inches for accurate results.");
            Inputs.Field<Double> distanceBraking = distanceBrakingInput.d("Distance").withDefault(36.0);
            awaitInputs(distanceBrakingInput);
            double safeDistanceBraking = Math.max(distanceBraking.get(), 15.0);

            List<Double> forwardBraking = step(new ForwardBraking(localizerFunction, drivetrainFunction, headingLinear, headingQuadratic, heading, safeDistanceBraking));
            if (forwardBraking.size() < 2) abort("Forward Braking stopped before it finished. Run the tuner again.");
            List<Double> strafeBraking = step(new StrafeBraking(localizerFunction, drivetrainFunction, headingLinear, headingQuadratic, heading, safeDistanceBraking));
            if (strafeBraking.size() < 2) abort("Strafe Braking stopped before it finished. Run the tuner again.");

            double forwardLinear = forwardBraking.get(0);
            double forwardQuadratic = forwardBraking.get(1);
            double strafeLinear = strafeBraking.get(0);
            double strafeQuadratic = strafeBraking.get(1);

            List<Double> forwardTranslational = step(new ForwardTranslational(localizerFunction, drivetrainFunction));
            List<Double> strafeTranslational = step(new StrafeTranslational(localizerFunction, drivetrainFunction, headingLinear, headingQuadratic, heading));

            double forwardTranslationalPrimary = forwardTranslational.get(0);
            double forwardTranslationalSecondary = forwardTranslational.get(1);
            double coast = forwardTranslational.get(2);
            double brake = forwardTranslational.get(3);

            double strafeTranslationalPrimary = strafeTranslational.get(0);
            double strafeTranslationalSecondary = strafeTranslational.get(1);

            measured("Forward Deceleration", "the natural forward deceleration", forwardDeceleration, true);
            measured("Strafe Deceleration", "the natural strafe deceleration", strafeDeceleration, true);
            measured("Forward Braking", "the linear coefficient", forwardLinear, false);
            measured("Forward Braking", "the quadratic coefficient", forwardQuadratic, false);
            measured("Strafe Braking", "the linear coefficient", strafeLinear, false);
            measured("Strafe Braking", "the quadratic coefficient", strafeQuadratic, false);
            measured("Forward Translational", "the primary kP", forwardTranslationalPrimary, MAX_TRANSLATIONAL_KP);
            measured("Forward Translational", "the secondary kP", forwardTranslationalSecondary, MAX_TRANSLATIONAL_KP);
            measured("Strafe Translational", "the primary kP", strafeTranslationalPrimary, MAX_TRANSLATIONAL_KP);
            measured("Strafe Translational", "the secondary kP", strafeTranslationalSecondary, MAX_TRANSLATIONAL_KP);
            measured("Forward Translational", "coast kV", coast, false);
            measured("Forward Translational", "brake kV", brake, false);

            result("maxAchievableForwardVelocity", forwardVelocity);
            result("maxAchievableStrafeVelocity", strafeVelocity);
            result("naturalForwardDeceleration", forwardDeceleration);
            result("naturalStrafeDeceleration", strafeDeceleration);
            result("headingBrakingLinearCoefficient", headingLinear);
            result("headingBrakingQuadraticCoefficient", headingQuadratic);
            result("heading kP", heading);
            result("forwardBrakingLinearCoefficient", forwardLinear);
            result("forwardBrakingQuadraticCoefficient", forwardQuadratic);
            result("strafeBrakingLinearCoefficient", strafeLinear);
            result("strafeBrakingQuadraticCoefficient", strafeQuadratic);
            result("forwardTranslational Primary kP", forwardTranslationalPrimary);
            result("forwardTranslational Secondary kP", forwardTranslationalSecondary);
            result("strafeTranslational Primary kP", strafeTranslationalPrimary);
            result("strafeTranslational Secondary kP", strafeTranslationalSecondary);
            result("coast kV", coast);
            result("brake kV", brake);

            code(Language.JAVA,
            "public static ForesightConfig foresightConfig = new ForesightConfig(\n" +
                    "            c -> {\n" +
                    "                Controller primaryTranslationalForward = Controller.proportional("+forwardTranslationalPrimary+");\n" +
                    "                Controller secondaryTranslationalForward = Controller.proportional("+forwardTranslationalSecondary+");\n" +
                    "                Controller primaryTranslationalLateral = Controller.proportional("+strafeTranslationalPrimary+");\n" +
                    "                Controller secondaryTranslationalLateral = Controller.proportional("+strafeTranslationalSecondary+");\n" +
                    "\n" +
                    "                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));\n" +
                    "                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));\n" +
                    "\n" +
                    "                c.coast.set(Controller.proportionalFeedforward("+coast+"));\n" +
                    "                c.brake.set(Controller.proportionalFeedforward("+brake+"));\n" +
                    "\n" +
                    "                c.headingFeedback.set(Controller.proportional("+heading+"));\n" +
                    "                c.headingBrakeCoefficients.set(Vector2D.cartesian("+headingLinear+", "+headingQuadratic+"));\n" +
                    "\n" +
                    "                c.linearBrakeCoefficients.set(Matrix.diag("+forwardLinear+", "+strafeLinear+"));\n" +
                    "                c.quadraticBrakeCoefficients.set(Matrix.diag("+forwardQuadratic+", "+strafeQuadratic+"));\n" +
                    "\n" +
                    "                c.maxAchievableForwardVelocity.set("+forwardVelocity+");\n" +
                    "                c.maxAchievableStrafeVelocity.set("+strafeVelocity+");\n" +
                    "                c.naturalForwardDeceleration.set("+forwardDeceleration+");\n" +
                    "                c.naturalStrafeDeceleration.set("+strafeDeceleration+");\n" +
                    "            }\n" +
                    "    );");
        }

        /**
         * Runs one step. If it fails, the tuning stops with the step's name and reason instead of the
         * exception ending the procedure without a message.
         */
        private <T> T step(TuningOpMode<T> opMode) throws InterruptedException {
            try {
                return runOpMode(opMode);
            } catch (RuntimeException e) {
                abort(opMode.name + " failed: " + e.getMessage());
                throw e; // not reached: abort() throws
            }
        }

        /**
         * A measured value that later steps drive with, or that goes into the generated config. Stops the
         * tuning if it is NaN, infinite or negative, or zero where it must be positive. A NaN heading kP,
         * for example, made every power the braking steps sent NaN; CachedMotor ignores NaN powers, so the
         * motors kept their last power and the robot drove off.
         */
        private double measured(String step, String name, double value, boolean positive) throws InterruptedException {
            if (!Double.isFinite(value) || value < 0 || (positive && value == 0)) {
                abort(step + " measured " + name + " = " + value + ", which can't be used. Run the tuner again.");
            }
            return value;
        }

        private double measured(String step, String name, double value, double max) throws InterruptedException {
            measured(step, name, value, true);
            if (value > max) {
                abort(step + " measured " + name + " = " + value + ", which is too high. Check the localization and run the tuner again.");
            }
            return value;
        }

        static double headingPower(Localizer localizer, double headingLinear, double headingQuadratic, double headingKP) {
            double angularVel = localizer.velocity().omega;
            double brakeDist = headingLinear * angularVel +
                    headingQuadratic * angularVel * angularVel * Math.signum(angularVel);
            double headingError = Angle.normalizeSigned(-localizer.pose().heading());
            double error = Angle.normalizeSigned(headingError - brakeDist);
            return Utils.clamp(Control.clampBrakingPower(headingKP * error / 2, angularVel, 0.3), -0.5, 0.5);
        }

        static double[] brakeFit(List<double[]> samples) {
            double[] c = quadraticFit(samples);
            if (c[0] >= 0 && c[1] >= 0) return c;

            boolean linear = c[0] >= 0;
            double sum = 0;
            double squares = 0;
            for (double[] sample : samples) {
                double x = linear ? sample[0] : sample[0] * sample[0];
                sum += x * sample[1];
                squares += x * x;
            }
            return linear ? new double[]{sum / squares, 0} : new double[]{0, sum / squares};
        }
    }

    private static class ForwardVelocity extends TuningOpMode<Double> {
        Function<HardwareMap, Localizer> localizerFunction;
        Function<HardwareMap, Drivetrain> drivetrainFunction;
        double distance;
        private final ArrayDeque<Double> velocities = new ArrayDeque<>();
        public static double RECORD_NUMBER = 10;

        public ForwardVelocity(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction, double distance) {
            super("Max Forward Velocity", "A tuner for finding the maximum achievable forward velocity. Point the robot at open space first. This will drive forward for " + distance + " inches and then likely drift past that position.", true);
            this.localizerFunction = localizerFunction;
            this.drivetrainFunction = drivetrainFunction;
            this.distance = distance;
        }

        @Override
        protected Double runTuningOpMode() throws InterruptedException {
            Localizer localizer = localizerFunction.apply(hardwareMap);
            Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

            boolean end = false;

            localizer.setPose(Pose.zero());
            localizer.update();

            DrivePowers power = new DrivePowers(1,0,0);

            for (int i = 0; i < RECORD_NUMBER; i++) {
                velocities.add(0.0);
            }

            Thread.sleep(1000);
            waitForStart();
            localizer.setPose(Pose.zero());
            localizer.update();
            MotionCheck check = new MotionCheck(true, 10);

            while (!end && !isStopRequested()) {
                localizer.update();
                check.check(localizer, drivetrain);
                if (Math.abs(localizer.pose().x()) > distance) {
                    end = true;
                    drivetrain.stop();
                } else {
                    drivetrain.drive(power, true);
                    double currentVelocity = Math.abs(localizer.twist().toVector2D().x());
                    velocities.addLast(currentVelocity);
                    velocities.removeFirst();
                }
            }

            drivetrain.stop();
            if (!end) throw new IllegalStateException("stopped before it finished");
            double average = 0;
            for (double velocity : velocities) {
                    average += velocity;
            }
            average /= velocities.size();
            return average;
        }
    }

    private static class StrafeVelocity extends TuningOpMode<Double> {
        Function<HardwareMap, Localizer> localizerFunction;
        Function<HardwareMap, Drivetrain> drivetrainFunction;
        double distance;
        private final ArrayDeque<Double> velocities = new ArrayDeque<>();
        public static double RECORD_NUMBER = 10;
        private final double headingLinear;
        private final double headingQuadratic;
        private final double headingKP;

        public StrafeVelocity(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction,
                              double headingLinear, double headingQuadratic, double headingKP, double distance) {
            super("Max Strafe Velocity", "A tuner for finding the maximum achievable strafe velocity. Point the robot so its left side faces open space first. This will drive left for " + distance + " inches and then likely drift past that position.", true);
            this.localizerFunction = localizerFunction;
            this.drivetrainFunction = drivetrainFunction;
            this.headingLinear = headingLinear;
            this.headingQuadratic = headingQuadratic;
            this.headingKP = headingKP;
            this.distance = distance;
        }

        @Override
        protected Double runTuningOpMode() throws InterruptedException {
            Localizer localizer = localizerFunction.apply(hardwareMap);
            Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

            boolean end = false;

            localizer.setPose(Pose.zero());
            localizer.update();

            for (int i = 0; i < RECORD_NUMBER; i++) {
                velocities.add(0.0);
            }

            Thread.sleep(1000);
            waitForStart();
            localizer.setPose(Pose.zero());
            localizer.update();
            MotionCheck check = new MotionCheck(false, 10);

            while (!end && !isStopRequested()) {
                localizer.update();
                check.check(localizer, drivetrain);
                if (Math.abs(localizer.pose().y()) > distance) {
                    end = true;
                    drivetrain.stop();
                } else {
                    drivetrain.drive(new DrivePowers(0, 1, ForesightTuner.headingPower(localizer, headingLinear, headingQuadratic, headingKP)), false);
                    double currentVelocity = Math.abs(localizer.twist().toVector2D().y());
                    velocities.addLast(currentVelocity);
                    velocities.removeFirst();
                }
            }

            drivetrain.stop();
            if (!end) throw new IllegalStateException("stopped before it finished");
            double average = 0;
            for (double velocity : velocities) {
                average += velocity;
            }
            average /= velocities.size();
            return average;
        }
    }

    private static class ForwardDeceleration extends TuningOpMode<Double> {
        Function<HardwareMap, Localizer> localizerFunction;
        Function<HardwareMap, Drivetrain> drivetrainFunction;
        double velocity;

        private final ArrayList<Double> accelerations = new ArrayList<>();

        private double previousVelocity;
        private long previousTimeNano;
        private boolean stopping;

        public ForwardDeceleration(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction, double velocity) {
            super("Forward Deceleration", "A tuner for finding the deceleration of the robot when moving forward. This will move forward until it reaches " + velocity + " inches per second.", true);

            this.localizerFunction = localizerFunction;
            this.drivetrainFunction = drivetrainFunction;
            this.velocity = velocity;
        }

        @Override
        protected Double runTuningOpMode() throws InterruptedException {
            Localizer localizer = localizerFunction.apply(hardwareMap);
            Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

            accelerations.clear();
            previousVelocity = 0;
            previousTimeNano = 0;
            stopping = false;

            localizer.setPose(Pose.zero());
            localizer.update();

            DrivePowers power = new DrivePowers(1, 0, 0);
            Thread.sleep(1000);
            waitForStart();
            localizer.setPose(Pose.zero());
            localizer.update();
            MotionCheck check = new MotionCheck(true, 3);

            drivetrain.drive(power, false);

            while (!stopping && !isStopRequested()) {
                localizer.update();
                check.check(localizer, drivetrain);
                double currentVelocity = localizer.twist().toVector2D().x();
                if (Math.abs(currentVelocity) > velocity) {
                    previousVelocity = currentVelocity;
                    previousTimeNano = System.nanoTime();

                    stopping = true;
                    drivetrain.stop(false);
                } else {
                    drivetrain.drive(power, false);
                }
            }

            boolean end = false;

            while (!end && !isStopRequested()) {
                localizer.update();
                drivetrain.stop(false);
                double currentVelocity = localizer.twist().toVector2D().x();
                long currentTimeNano = System.nanoTime();
                double dt = (currentTimeNano - previousTimeNano) / 1e9;

                if (dt > 0) {
                    double acceleration = (currentVelocity - previousVelocity) / dt;
                    accelerations.add(acceleration);
                }

                previousVelocity = currentVelocity;
                previousTimeNano = currentTimeNano;

                if (Math.abs(currentVelocity) <= 1) {
                    end = true;
                }
            }

            drivetrain.stop(false);
            if (!end) throw new IllegalStateException("stopped before it finished");

            double average = 0;

            for (double acceleration : accelerations) {
                average += acceleration;
            }

            if (accelerations.isEmpty()) {
                return 0.0;
            }

            average /= accelerations.size();

            return Math.abs(average);
        }
    }

    private static class StrafeDeceleration extends TuningOpMode<Double> {
        Function<HardwareMap, Localizer> localizerFunction;
        Function<HardwareMap, Drivetrain> drivetrainFunction;
        double velocity;

        private final ArrayList<Double> accelerations = new ArrayList<>();

        private double previousVelocity;
        private long previousTimeNano;
        private boolean stopping;
        private final double headingLinear;
        private final double headingQuadratic;
        private final double headingKP;

        public StrafeDeceleration(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction,
                                  double headingLinear, double headingQuadratic, double headingKP, double velocity) {
            super("Strafe Deceleration", "A tuner for finding the deceleration of the robot when moving laterally. This will drive left until it reaches " + velocity + " inches per second.", true);

            this.localizerFunction = localizerFunction;
            this.drivetrainFunction = drivetrainFunction;
            this.headingLinear = headingLinear;
            this.headingQuadratic = headingQuadratic;
            this.headingKP = headingKP;
            this.velocity = velocity;
        }

        @Override
        protected Double runTuningOpMode() throws InterruptedException {
            Localizer localizer = localizerFunction.apply(hardwareMap);
            Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

            accelerations.clear();
            previousVelocity = 0;
            previousTimeNano = 0;
            stopping = false;

            localizer.setPose(Pose.zero());
            localizer.update();

            DrivePowers power = new DrivePowers(0, 1, 0);
            Thread.sleep(1000);
            waitForStart();
            localizer.setPose(Pose.zero());
            localizer.update();
            MotionCheck check = new MotionCheck(false, 3);

            drivetrain.drive(power, false);

            while (!stopping && !isStopRequested()) {
                localizer.update();
                check.check(localizer, drivetrain);
                double currentVelocity = localizer.twist().toVector2D().y();
                if (Math.abs(currentVelocity) > velocity) {
                    previousVelocity = currentVelocity;
                    previousTimeNano = System.nanoTime();

                    stopping = true;
                    drivetrain.stop(false);
                } else {
                    drivetrain.drive(new DrivePowers(0, 1, ForesightTuner.headingPower(localizer, headingLinear, headingQuadratic, headingKP)), false);
                }
            }

            boolean end = false;

            while (!end && !isStopRequested()) {
                drivetrain.stop(false);
                localizer.update();
                double currentVelocity = localizer.twist().toVector2D().y();
                long currentTimeNano = System.nanoTime();
                double dt = (currentTimeNano - previousTimeNano) / 1e9;

                if (dt > 0) {
                    double acceleration = (currentVelocity - previousVelocity) / dt;
                    accelerations.add(acceleration);
                }

                previousVelocity = currentVelocity;
                previousTimeNano = currentTimeNano;

                if (Math.abs(currentVelocity) <= 1) {
                    end = true;
                }
            }

            drivetrain.stop(false);
            if (!end) throw new IllegalStateException("stopped before it finished");

            double average = 0;

            for (double acceleration : accelerations) {
                average += acceleration;
            }

            if (accelerations.isEmpty()) {
                return 0.0;
            }

            average /= accelerations.size();

            return Math.abs(average);
        }
    }

    private static class HeadingBraking extends TuningOpMode<List<Double>> {
        Function<HardwareMap, Localizer> localizerFunction;
        Function<HardwareMap, Drivetrain> drivetrainFunction;

        private static double[] POWERS;
        public static double MAX_BRAKE_TIME = 3; //seconds, the robot shouldn't take longer than this to brake

        public static int trials = 12;
        public static double maxPower = 1;
        public static double minPower = 0.2;
        public static double bias = 1.5; // how much it favors doing trials with higher powers
        public static double brakingPower = 0.001;

        private final ElapsedTime timer = new ElapsedTime();

        private final List<double[]> velocityToBrakingDistance = new ArrayList<>();
        private State state = State.DRIVE;
        private int iteration = 0;
        private int direction;
        private double power;

        private double startHeading;
        private double measuredVelocity;
        private int brakeLoops;
        private double totalHeading;
        private double previousHeading;
    //    private VoltageSensor voltageSensor;

        public HeadingBraking(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction) {
            super("Heading Braking", "A tuner for finding the Heading Braking Coefficients. The robot will turn back at forth at various speed levels.", false);

            this.localizerFunction = localizerFunction;
            this.drivetrainFunction = drivetrainFunction;
        }

        @Override
        protected List<Double> runTuningOpMode() throws InterruptedException {
            Localizer localizer = localizerFunction.apply(hardwareMap);
            Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

            localizer.setPose(Pose.zero());
            localizer.update();

            List<Double> coefficients = Collections.emptyList();

            POWERS = biasedGradient(trials, maxPower, minPower, bias);

            Thread.sleep(1000);
            waitForStart();
            localizer.setPose(Pose.zero());
            localizer.update();
            timer.reset();

            while (state != State.DONE && !isStopRequested()) {
                localizer.update();
                double currentHeading = localizer.pose().heading();
                totalHeading += Angle.normalizeSigned(currentHeading - previousHeading);
                previousHeading = currentHeading;

                direction = (iteration % 2 == 0) ? 1 : -1;
                if (iteration < POWERS.length) {
                    power = POWERS[iteration];
                }

    //            if (state != State.DONE) {
    //                double voltage = voltageSensor.getVoltage();
    //                double duty = state == State.BRAKE ? -brakingPower * direction: power * direction;
    //                double appliedVoltage = voltage * duty;
    //            }

                switch (state) {
                    case DRIVE: {
                        if (timer.seconds() > 2) {
                            startHeading = totalHeading;
                            measuredVelocity = Math.abs(localizer.velocity().omega);

                            drivetrain.drive(new DrivePowers(0.0, 0.0, -brakingPower * direction), false);
                            state = State.BRAKE;
                            brakeLoops = 0;
                            timer.reset();
                            break;
                        }
                        drivetrain.drive(new DrivePowers(0.0, 0.0, power * direction), false);
                        break;
                    }
                    case BRAKE: {
                        if (Math.abs(localizer.velocity().omega) > 0.05 && timer.seconds() < MAX_BRAKE_TIME) {
                            drivetrain.drive(new DrivePowers(0.0, 0.0, -brakingPower * direction), false);
                            brakeLoops++;
                            break;
                        }
                        if (brakeLoops == 0) {
                            drivetrain.stop();
                            throw new IllegalStateException("the robot was not turning when trial " + (iteration + 1)
                                    + " started braking. Check the drive motors and that the localizer's heading updates.");
                        }

                        double endHeading = totalHeading;
                        double brakingDistance = Math.abs(endHeading - startHeading);

                        velocityToBrakingDistance.add(new double[]{measuredVelocity, brakingDistance});

                        iteration++;

                        if (iteration >= POWERS.length) {
                            drivetrain.stop();

                            double[] c = ForesightTuner.brakeFit(velocityToBrakingDistance);
                            coefficients = Arrays.asList(c[0], c[1]);

                            state = State.DONE;
                        } else {
                            timer.reset();
                            state = State.DRIVE;
                        }
                        break;
                    }
                    case DONE: {}
                }
            }


            return coefficients;
        }

        private enum State {
            DRIVE,
            BRAKE,
            DONE
        }

        private static double[] biasedGradient(
                int count,
                double max,
                double min,
                double bias
        ) {
            if (count < 2) return new double[]{  max};

            double[] values = new double[count];

            for (int i = 0; i < count; i++) {
                double t = (double) i / (count - 1);

                double curved = 1 - Math.pow(t, bias);

                values[i] = min + curved * (max - min);
            }

            return values;
        }
    }

    private static class HeadingTuner extends TuningOpMode<Double> {
        Function<HardwareMap, Localizer> localizerFunction;
        Function<HardwareMap, Drivetrain> drivetrainFunction;

        private static final double POWER = 0.4;
        private static final double RUNTIME = 1.2;
        private static final int SAMPLES = 15;
        public static double ALPHA = 12;

        private double tau;
        private double K;
        private double kV;
        private double kA;
        private double vMax = 0;
        private final List<Double> times = new ArrayList<>();
        private final List<Double> velocities = new ArrayList<>();
        private final ElapsedTime timer = new ElapsedTime();
        private boolean done = false;
        private double lastTime = 0.0;

        public HeadingTuner(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction) {
            super("Heading Tuner", "A tuner for finding the Heading Tuning Coefficients using system identification. This will spin the robot in place for a couple seconds.", false);
            this.localizerFunction = localizerFunction;
            this.drivetrainFunction = drivetrainFunction;
        }

        @Override
        protected Double runTuningOpMode() throws InterruptedException {
            Localizer localizer = localizerFunction.apply(hardwareMap);
            Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

            localizer.setPose(Pose.zero());
            localizer.update();

            times.clear();
            velocities.clear();
            done = false;
            vMax = 0;
            lastTime = 0.0;

            Thread.sleep(1000);
            waitForStart();
            localizer.setPose(Pose.zero());
            localizer.update();
            timer.reset();
            lastTime = timer.seconds();
            drivetrain.drive(new DrivePowers(0.0, 0.0, POWER), false);

            while (!done && !isStopRequested()) {
                double now = timer.seconds();
                double dt = now - lastTime;
                if (dt <= 0) dt = 1e-6;
                lastTime = now;

                localizer.update();

                if (!done) {
                    times.add(timer.seconds());

                    double turnVel = Math.abs(localizer.velocity().omega);
                    vMax = Math.max(vMax, turnVel / POWER);

                    velocities.add(turnVel);

                    if (timer.seconds() >= RUNTIME) {
                        done = true;
                        systemIdentification();
                        drivetrain.drive(new DrivePowers(0.0, 0.0, 0.0), false);
                    } else {
                        drivetrain.drive(new DrivePowers(0.0, 0.0, POWER), false);
                    }
                }
            }

            drivetrain.drive(new DrivePowers(0.0, 0.0, 0.0), true);
            return calculatekP(ALPHA);
        }

        private double calculatekP(double alpha) {
            kV = 1 / K;
            kA = tau / K;
            return tau * alpha * alpha / K;
        }

        private void systemIdentification() {
            int N = times.size();
            if (N < 4) {
                throw new IllegalArgumentException("Failed calibration.");
            }

            int start = Math.max(0, N - SAMPLES);
            double samples = N - start;
            double sum = 0;
            for (int i = start; i < N; i++) sum += velocities.get(i);
            double A = sum / samples;
            this.K = A / POWER;

            List<Double> y = new ArrayList<>();
            List<Double> x = new ArrayList<>();
            for (int i = 0; i < N; i++) {
                double vel = velocities.get(i) / POWER;
                if (vel > 0.8 * K) continue;
                if (vel < 0.1 * K) continue;
                y.add(Math.log(K - vel));
                x.add(times.get(i));
            }
            double[] linReg = linearFit(
                    x.toArray(new Double[0]),
                    y.toArray(new Double[0])
            );
            // With fewer than two samples between 10% and 80% the slope is NaN, which `== 0` let through.
            if (x.size() < 2 || !Double.isFinite(linReg[1]) || linReg[1] >= 0) {
                throw new IllegalArgumentException("Failed calibration: only " + x.size()
                        + " samples while the robot sped up.");
            }
            this.tau = -1.0/linReg[1];
        }
    }

    private static class ForwardBraking extends TuningOpMode<List<Double>> {
        Function<HardwareMap, Localizer> localizerFunction;
        Function<HardwareMap, Drivetrain> drivetrainFunction;
        private final double headingLinear;
        private final double headingQuadratic;
        private final double headingKP;

        private double[] POWERS;
        public double MAX_BRAKE_TIME = 7.0;
        public int trials = 10;
        public double maxPower = 1;
        public double minPower = 0.35;
        public double bias = 1.5;
        public double brakingPower = 0.001;
        public double distance;
        public double IDLE_SECONDS = 1;
        /** Stops the robot if it gets this many inches past the test's ends. */
        public double OVERRUN = 24;
        /** Stops the robot if it drifts this many inches across the test's direction. */
        public double DRIFT = 48;

        private final ElapsedTime timer = new ElapsedTime();
        private final List<double[]> velocityToBrakingDistance = new ArrayList<>();
        private State state = State.DRIVE;
        private int iteration = 0;
        private int direction;
        private double power;
        private Vector2D startPosition;
        private double measuredVelocity;
        private int brakeLoops;

        public ForwardBraking(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction,
                              double headingLinear, double headingQuadratic, double headingKP, double distance) {
            super("Forward Braking", "A tuner for finding the Forward Braking Coefficients by driving forward and backward at various speeds. Please ensure that you have plenty of room at least " + distance + " inches ahead of the robot, but also tile space behind and laterally around the robot.", true);
            this.localizerFunction = localizerFunction;
            this.drivetrainFunction = drivetrainFunction;
            this.headingLinear = headingLinear;
            this.headingQuadratic = headingQuadratic;
            this.headingKP = headingKP;
            this.distance = distance;
        }

        @Override
        protected List<Double> runTuningOpMode() throws InterruptedException {
            Localizer localizer = localizerFunction.apply(hardwareMap);
            Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

            localizer.setPose(Pose.zero());
            localizer.update();

            POWERS = biasedGradient(trials, maxPower, minPower, bias);

            List<Double> coefficients = Collections.emptyList();

            Thread.sleep(1000);
            waitForStart();
            localizer.setPose(Pose.zero());
            localizer.update();
            timer.reset();
            MotionCheck check = new MotionCheck(true, 10);

            drivetrain.drive(new DrivePowers(maxPower,0,0), false);

            while (state != State.DONE && !isStopRequested()) {
                localizer.update();
                if (Math.abs(localizer.pose().x()) > distance + OVERRUN || localizer.pose().x() < -OVERRUN || Math.abs(localizer.pose().y()) > DRIFT) {
                    drivetrain.stop();
                    throw new IllegalStateException(String.format(Locale.US,
                            "stopped the robot at (%.0f, %.0f): more than %.0f in past the test's ends or %.0f in across them",
                            localizer.pose().x(), localizer.pose().y(), OVERRUN, DRIFT));
                }
                direction = (iteration % 2 == 0) ? 1 : -1;
                if (iteration < POWERS.length) {
                    power = POWERS[iteration];
                }

                switch (state) {
                    case DRIVE: {
                        check.check(localizer, drivetrain);
                        if ((direction > 0 && Math.abs(localizer.pose().x()) >= distance) || (direction < 0 && Math.abs(localizer.pose().x()) <= 12)) {
                            startPosition = localizer.pose().toVector2D();
                            measuredVelocity = localizer.velocity().toVector2D().magnitude();

                            brake(drivetrain, localizer);
                            state = State.BRAKE;
                            brakeLoops = 0;
                            timer.reset();
                            break;
                        }
                        drive(drivetrain, localizer);
                        break;
                    }
                    case BRAKE: {
                        if (localizer.velocity().toVector2D().x() * direction > 0.25 && timer.seconds() < MAX_BRAKE_TIME) {
                            brake(drivetrain, localizer);
                            brakeLoops++;
                            break;
                        }

                        collectTrialData(localizer, drivetrain);
                        break;
                    }
                    case WAIT: {
                        drivetrain.stop();
                        if (timer.seconds() > IDLE_SECONDS) {
                            state = State.DRIVE;
                            check.reset(localizer.pose(), direction);
                        }
                        break;
                    }
                    case DONE: {}
                }
            }

            if (state == State.DONE) {
                double[] c = ForesightTuner.brakeFit(velocityToBrakingDistance);
                coefficients = Arrays.asList(c[0], c[1]);
            }

            return coefficients;
        }

        private void drive(Drivetrain drivetrain, Localizer localizer) {
            drivetrain.drive(new DrivePowers(power * direction, 0.0, ForesightTuner.headingPower(localizer, headingLinear, headingQuadratic, headingKP)), false);
        }

        private void brake(Drivetrain drivetrain, Localizer localizer) {
            double headingPower = ForesightTuner.headingPower(localizer, headingLinear, headingQuadratic, headingKP);
            double brake = -brakingPower * direction;
            double minBrake = Math.abs(headingPower) + 0.001;

            if (direction > 0) {
                brake = Math.min(brake, -minBrake);
            } else {
                brake = Math.max(brake, minBrake);
            }

            drivetrain.drive(new DrivePowers(brake, 0, headingPower), false);
        }

        private void collectTrialData(Localizer localizer, Drivetrain drivetrain) {
            Vector2D endPosition = localizer.pose().toVector2D();
            double brakingDistance = endPosition.minus(startPosition).magnitude();

            velocityToBrakingDistance.add(new double[]{measuredVelocity, brakingDistance});

            iteration++;

            if (iteration >= POWERS.length) {
                drivetrain.stop();
                state = State.DONE;
            } else {
                state = State.WAIT;
                timer.reset();
            }
        }

        private enum State {
            DRIVE,
            BRAKE,
            WAIT,
            DONE
        }

        private static double[] biasedGradient(int count, double max, double min, double bias) {
            if (count < 2) return new double[]{max};
            double[] values = new double[count];
            for (int i = 0; i < count; i++) {
                double t = (double) i / (count - 1);
                double curved = 1 - Math.pow(t, bias);
                values[i] = min + curved * (max - min);
            }
            return values;
        }
    }

    private static class StrafeBraking extends TuningOpMode<List<Double>> {
        Function<HardwareMap, Localizer> localizerFunction;
        Function<HardwareMap, Drivetrain> drivetrainFunction;
        private final double headingLinear;
        private final double headingQuadratic;
        private final double headingKP;

        private double[] POWERS;
        public double MAX_BRAKE_TIME = 7.0;
        public int trials = 10;
        public double maxPower = 1;
        public double minPower = 0.4;
        public double bias = 1.5;
        public double brakingPower = 0.001;
        public double distance;
        public double IDLE_SECONDS = 1;
        /** Stops the robot if it gets this many inches past the test's ends. */
        public double OVERRUN = 24;
        /** Stops the robot if it drifts this many inches across the test's direction. */
        public double DRIFT = 48;

        private final ElapsedTime timer = new ElapsedTime();
        private final List<double[]> velocityToBrakingDistance = new ArrayList<>();
        private State state = State.DRIVE;
        private int iteration = 0;
        private int direction;
        private double power;
        private Vector2D startPosition;
        private double measuredVelocity;
        private int brakeLoops;

        public StrafeBraking(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction,
                             double headingLinear, double headingQuadratic, double headingKP, double distance) {
            super("Strafe Braking", "A tuner for finding the Strafe Braking Coefficients by strafing left and right at various speeds. Please ensure that you have plenty of room at least " + distance + " inches to the left and right of the robot and space in front and behind the robot.", true);
            this.localizerFunction = localizerFunction;
            this.drivetrainFunction = drivetrainFunction;
            this.headingLinear = headingLinear;
            this.headingQuadratic = headingQuadratic;
            this.headingKP = headingKP;
            this.distance = distance;
        }

        @Override
        protected List<Double> runTuningOpMode() throws InterruptedException {
            Localizer localizer = localizerFunction.apply(hardwareMap);
            Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

            localizer.setPose(Pose.zero());
            localizer.update();

            POWERS = biasedGradient(trials, maxPower, minPower, bias);

            List<Double> coefficients = Collections.emptyList();

            Thread.sleep(1000);
            waitForStart();
            localizer.setPose(Pose.zero());
            localizer.update();
            timer.reset();
            MotionCheck check = new MotionCheck(false, 10);

            drivetrain.drive(new DrivePowers(0,maxPower,0), false);

            while (state != State.DONE && !isStopRequested()) {
                localizer.update();
                if (Math.abs(localizer.pose().y()) > distance + OVERRUN || localizer.pose().y() < -OVERRUN || Math.abs(localizer.pose().x()) > DRIFT) {
                    drivetrain.stop();
                    throw new IllegalStateException(String.format(Locale.US,
                            "stopped the robot at (%.0f, %.0f): more than %.0f in past the test's ends or %.0f in across them",
                            localizer.pose().x(), localizer.pose().y(), OVERRUN, DRIFT));
                }
                direction = (iteration % 2 == 0) ? 1 : -1;
                if (iteration < POWERS.length) {
                    power = POWERS[iteration];
                }

                switch (state) {
                    case DRIVE: {
                        check.check(localizer, drivetrain);
                        if ((direction > 0 && Math.abs(localizer.pose().y()) > distance) ||
                                (direction < 0 && Math.abs(localizer.pose().y()) <= 6)) {
                            startPosition = localizer.pose().toVector2D();
                            measuredVelocity = localizer.velocity().toVector2D().magnitude();

                            brake(drivetrain, localizer);
                            state = State.BRAKE;
                            brakeLoops = 0;
                            timer.reset();
                            break;
                        }
                        drive(drivetrain, localizer);
                        break;
                    }
                    case BRAKE: {
                        if (localizer.velocity().toVector2D().y() * direction > 0.25 && timer.seconds() < MAX_BRAKE_TIME) {
                            brake(drivetrain, localizer);
                            brakeLoops++;
                            break;
                        }

                        collectTrialData(localizer, drivetrain);
                        break;
                    }
                    case WAIT: {
                        drivetrain.stop();
                        if (timer.seconds() > IDLE_SECONDS) {
                            state = State.DRIVE;
                            check.reset(localizer.pose(), direction);
                        }
                        break;
                    }
                    case DONE: {}
                }
            }

            if (state == State.DONE) {
                double[] c = ForesightTuner.brakeFit(velocityToBrakingDistance);
                coefficients = Arrays.asList(c[0], c[1]);
            }

            return coefficients;
        }

        private void drive(Drivetrain drivetrain, Localizer localizer) {
            drivetrain.drive(new DrivePowers(0.0, power * direction, ForesightTuner.headingPower(localizer, headingLinear, headingQuadratic, headingKP)), false);
        }

        private void brake(Drivetrain drivetrain, Localizer localizer) {
            double headingPower = ForesightTuner.headingPower(localizer, headingLinear, headingQuadratic, headingKP);
            double brake = -brakingPower * direction;
            double minBrake = Math.abs(headingPower) + 0.001;

            if (direction > 0) {
                brake = Math.min(brake, -minBrake);
            } else {
                brake = Math.max(brake, minBrake);
            }

            drivetrain.drive(new DrivePowers(0, brake, headingPower), false);
        }

        private void collectTrialData(Localizer localizer, Drivetrain drivetrain) {
            Vector2D endPosition = localizer.pose().toVector2D();
            double brakingDistance = endPosition.minus(startPosition).magnitude();

            velocityToBrakingDistance.add(new double[]{measuredVelocity, brakingDistance});

            iteration++;

            if (iteration >= POWERS.length) {
                drivetrain.stop();
                state = State.DONE;
            } else {
                state = State.WAIT;
                timer.reset();
            }
        }

        private enum State {
            DRIVE,
            BRAKE,
            WAIT,
            DONE
        }

        private static double[] biasedGradient(int count, double max, double min, double bias) {
            if (count < 2) return new double[]{max};
            double[] values = new double[count];
            for (int i = 0; i < count; i++) {
                double t = (double) i / (count - 1);
                double curved = 1 - Math.pow(t, bias);
                values[i] = min + curved * (max - min);
            }
            return values;
        }
    }

    private static class ForwardTranslational extends TuningOpMode<List<Double>> {
        Function<HardwareMap, Localizer> localizerFunction;
        Function<HardwareMap, Drivetrain> drivetrainFunction;

        public static double ALPHA_LARGE = 10.2;
        public static double ALPHA_SMALL = 6.2;
        private final double VEL_AGGRESSIVENESS = 0.85;
        private final double POWER = 0.4;
        private final double RUNTIME = 1.2;
        private final int SAMPLES = 15;

        private double tau;
        private double K;
        private double kV;
        private double kA;
        private double vMax = 0;
        private final List<Double> times = new ArrayList<>();
        private final List<Double> velocities = new ArrayList<>();
        private final ElapsedTime timer = new ElapsedTime();
        private boolean done = false;
        private double lastTime = 0.0;

        public ForwardTranslational(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction) {
            super("Forward Translational", "A tuner for finding the Forward Translational kP coefficients using system identification. This will move around 12-24 inches in front of the robot and then stop.", false);
            this.localizerFunction = localizerFunction;
            this.drivetrainFunction = drivetrainFunction;
        }

        @Override
        protected List<Double> runTuningOpMode() throws InterruptedException {
            Localizer localizer = localizerFunction.apply(hardwareMap);
            Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

            localizer.setPose(Pose.zero());
            localizer.update();

            times.clear();
            velocities.clear();
            done = false;
            vMax = 0;
            lastTime = 0.0;

            Thread.sleep(1000);
            waitForStart();
            localizer.setPose(Pose.zero());
            localizer.update();
            timer.reset();
            lastTime = timer.seconds();
            drivetrain.drive(new DrivePowers(POWER, 0.0, 0.0), false);

            while (!done && !isStopRequested()) {
                double now = timer.seconds();
                double dt = now - lastTime;
                if (dt <= 0) dt = 1e-6;
                lastTime = now;

                localizer.update();

                if (!done) {
                    times.add(timer.seconds());

                    double forwardVelocity = Math.abs(localizer.twist().toVector2D().x());
                    vMax = Math.max(vMax, forwardVelocity / POWER);

                    velocities.add(forwardVelocity);

                    if (timer.seconds() >= RUNTIME) {
                        done = true;
                        systemIdentification();
                        drivetrain.drive(new DrivePowers(0.0, 0.0, 0.0), false);
                    } else {
                        drivetrain.drive(new DrivePowers(POWER, 0.0, 0.0), false);
                    }
                }
            }

            drivetrain.drive(new DrivePowers(0.0, 0.0, 0.0), true);

            double kP_large = calculatekP(ALPHA_LARGE);
            double kP_small = calculatekP(ALPHA_SMALL);

            //  kP_large, kP_small, coast kV, and brake kV (scaled by aggressiveness factor)
            return Arrays.asList(kP_large, kP_small, kV, kV * VEL_AGGRESSIVENESS);
        }

        private double calculatekP(double alpha) {
            kV = 1 / K;
            kA = tau / K;
            return tau * alpha * alpha / K;
        }

        private void systemIdentification() {
            int N = times.size();
            if (N < 4) {
                throw new IllegalArgumentException("Failed calibration.");
            }

            int start = Math.max(0, N - SAMPLES);
            double samples = N - start;
            double sum = 0;
            for (int i = start; i < N; i++) sum += velocities.get(i);
            double A = sum / samples;
            this.K = A / POWER;

            List<Double> y = new ArrayList<>();
            List<Double> x = new ArrayList<>();
            for (int i = 0; i < N; i++) {
                double vel = velocities.get(i) / POWER;
                if (vel > 0.8 * K) continue;
                if (vel < 0.1 * K) continue;
                y.add(Math.log(K - vel));
                x.add(times.get(i));
            }
            double[] linReg = linearFit(
                    x.toArray(new Double[0]),
                    y.toArray(new Double[0])
            );
            // With fewer than two samples between 10% and 80% the slope is NaN, which `== 0` let through.
            if (x.size() < 2 || !Double.isFinite(linReg[1]) || linReg[1] >= 0) {
                throw new IllegalArgumentException("Failed calibration: only " + x.size()
                        + " samples while the robot sped up.");
            }
            this.tau = -1.0/linReg[1];
        }
    }

    private static class StrafeTranslational extends TuningOpMode<List<Double>> {
        Function<HardwareMap, Localizer> localizerFunction;
        Function<HardwareMap, Drivetrain> drivetrainFunction;
        public static double ALPHA_LARGE = 10.2;
        public static double ALPHA_SMALL = 6.2;
        private final double POWER = 0.4;
        private final double RUNTIME = 1.2;
        private final int SAMPLES = 15;
        private final double headingLinear;
        private final double headingQuadratic;
        private final double headingKP;

        private double tau;
        private double K;
        private double kV;
        private double kA;
        private double vMax = 0;
        private final List<Double> times = new ArrayList<>();
        private final List<Double> velocities = new ArrayList<>();
        private final ElapsedTime timer = new ElapsedTime();
        private boolean done = false;
        private double lastTime = 0.0;

        public StrafeTranslational(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction,
                                   double headingLinear, double headingQuadratic, double headingKP) {
            super("Strafe Translational", "A tuner for finding the Strafe Translational kP coefficients using system identification. This will move around 12-24 inches to the left and right of the robot and then stop.", false);
            this.localizerFunction = localizerFunction;
            this.drivetrainFunction = drivetrainFunction;
            this.headingLinear = headingLinear;
            this.headingQuadratic = headingQuadratic;
            this.headingKP = headingKP;
        }

        @Override
        protected List<Double> runTuningOpMode() throws InterruptedException {
            Localizer localizer = localizerFunction.apply(hardwareMap);
            Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

            localizer.setPose(Pose.zero());
            localizer.update();

            times.clear();
            velocities.clear();
            done = false;
            vMax = 0;
            lastTime = 0.0;

            Thread.sleep(1000);
            waitForStart();
            localizer.setPose(Pose.zero());
            localizer.update();
            timer.reset();
            lastTime = timer.seconds();
            drivetrain.drive(new DrivePowers(0.0, POWER, 0.0), false);

            while (!done && !isStopRequested()) {
                double now = timer.seconds();
                double dt = now - lastTime;
                if (dt <= 0) dt = 1e-6;
                lastTime = now;

                localizer.update();

                if (!done) {
                    times.add(timer.seconds());

                    double lateralVelocity = Math.abs(localizer.twist().toVector2D().y());
                    vMax = Math.max(vMax, lateralVelocity / POWER);

                    velocities.add(lateralVelocity);

                    if (timer.seconds() >= RUNTIME) {
                        done = true;
                        systemIdentification();
                        drivetrain.drive(new DrivePowers(0.0, 0.0, 0.0), false);
                    } else {
                        drivetrain.drive(new DrivePowers(0.0, POWER, ForesightTuner.headingPower(localizer, headingLinear, headingQuadratic, headingKP)), false);
                    }
                }
            }

            drivetrain.drive(new DrivePowers(0.0, 0.0, 0.0), true);

            double kP_large = calculatekP(ALPHA_LARGE);
            double kP_small = calculatekP(ALPHA_SMALL);

            return Arrays.asList(kP_large, kP_small);
        }

        private double calculatekP(double alpha) {
            kV = 1 / K;
            kA = tau / K;
            return tau * alpha * alpha / K;
        }

        private void systemIdentification() {
            int N = times.size();
            if (N < 4) {
                throw new IllegalArgumentException("Failed calibration.");
            }

            int start = Math.max(0, N - SAMPLES);
            double samples = N - start;
            double sum = 0;
            for (int i = start; i < N; i++) sum += velocities.get(i);
            double A = sum / samples;
            this.K = A / POWER;

            List<Double> y = new ArrayList<>();
            List<Double> x = new ArrayList<>();
            for (int i = 0; i < N; i++) {
                double vel = velocities.get(i) / POWER;
                if (vel > 0.8 * K) continue;
                if (vel < 0.1 * K) continue;
                y.add(Math.log(K - vel));
                x.add(times.get(i));
            }
            double[] linReg = linearFit(
                    x.toArray(new Double[0]),
                    y.toArray(new Double[0])
            );
            // With fewer than two samples between 10% and 80% the slope is NaN, which `== 0` let through.
            if (x.size() < 2 || !Double.isFinite(linReg[1]) || linReg[1] >= 0) {
                throw new IllegalArgumentException("Failed calibration: only " + x.size()
                        + " samples while the robot sped up.");
            }
            this.tau = -1.0/linReg[1];
        }
    }

    private static class MotionCheck {
        private static final double PROGRESS_SECONDS = 2;
        private static final double PROGRESS_INCHES = 1;
        private static final double WRONG_AXIS_INCHES = 12;
        private static final double DIRECTION_SECONDS = 0.3;
        private static final double DIRECTION_INCHES = 2;

        private final ElapsedTime timer = new ElapsedTime();
        private final ElapsedTime progressTimer = new ElapsedTime();
        private final boolean forward;
        private final double maxSeconds;
        private Pose start;
        private int direction;
        private double furthest;
        private boolean directionChecked;

        MotionCheck(boolean forward, double maxSeconds) {
            this.forward = forward;
            this.maxSeconds = maxSeconds;
            reset(Pose.zero(), 1);
        }

        void reset(Pose start, int direction) {
            this.start = start;
            this.direction = direction;
            furthest = 0;
            directionChecked = false;
            timer.reset();
            progressTimer.reset();
        }

        void check(Localizer localizer, Drivetrain drivetrain) {
            Pose pose = localizer.pose();
            if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y()) || !Double.isFinite(pose.heading())) {
                fail(drivetrain, "localizer returned " + pose + ", check the localizer config");
            }

            double main = (forward ? pose.x() - start.x() : pose.y() - start.y()) * direction;
            double cross = forward ? pose.y() - start.y() : pose.x() - start.x();
            Vector2D twist = localizer.twist().toVector2D();
            double velocity = (forward ? twist.x() : twist.y()) * direction;

            if (Math.abs(cross) > Math.max(WRONG_AXIS_INCHES, Math.abs(main))) {
                fail(drivetrain, "robot moved along the wrong axis, check pod ports and directions");
            }

            if (!directionChecked && (timer.seconds() > DIRECTION_SECONDS || Math.abs(main) > DIRECTION_INCHES)) {
                if (velocity < -1) {
                    fail(drivetrain, "robot moved the wrong way, check motor directions and rollers");
                }
                if (velocity > 1) directionChecked = true;
            }

            if (main > furthest + PROGRESS_INCHES) {
                furthest = main;
                progressTimer.reset();
            }
            if (progressTimer.seconds() > PROGRESS_SECONDS) {
                fail(drivetrain, "robot isn't moving, check motors and localizer");
            }
            if (timer.seconds() > maxSeconds) {
                fail(drivetrain, "robot took too long, check localizer");
            }
        }

        private void fail(Drivetrain drivetrain, String message) {
            drivetrain.stop();
            throw new IllegalStateException(message);
        }
    }
}
