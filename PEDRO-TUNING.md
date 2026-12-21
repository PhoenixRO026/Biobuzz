# Biobuzz | Pedro 3.0 field checklist

**Goal** — Get three generated Java configurations and prove the robot follows a line and a curve.

Use the Biobuzz branch `pedro-3-autotune`. It includes Pedro 3.0.1 and AutoTune 1.0.1 with procedures adapted from [Quickstart v3.0.2](https://github.com/Pedro-Pathing/Quickstart/tree/v3.0.2). No separate project is needed. The Coman branch still uses Pedro 2.1.2.

## 1. Before going to the field

- [ ] With a clean working tree, run `git fetch origin` then `git switch pedro-3-autotune`. If already on that branch, run `git pull --ff-only`. Open Biobuzz in Android Studio and sync Gradle while online. Use Android Studio’s embedded JDK 21. Build TeamCode.
- [ ] Open [Constants.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java). After each tuner, copy its entire Java declaration over the matching declaration, save, deploy TeamCode again and refresh AutoTune. The fields in order are `drivetrainConfig`, `localizerConfig` and `foresightConfig`. The last one starts as null. Manual drive works without Foresight. Hold, Line, Curve and Interpolation require it.
- [ ] Assign one person to the laptop and one at the Driver Station with a finger ready for STOP. Only the local crew starts movement. Use a phone on cellular for the remote call while the laptop is on robot Wi-Fi.
- [ ] Have a tape measure, tape marks, stable blocks, charged battery and clear tiles. Fit the normal match hardware. Keep people clear during powered runs. Stop if motion is unexpected or tracking freezes.
- [ ] Deploy TeamCode to the Control Hub. Confirm the right robot configuration is active. Join the Control Hub Wi-Fi and open [AutoTune](http://192.168.43.1:10158). Follow the page and Driver Station prompts for each run. If you see only the old Tuning menu, verify which project you deployed.

## 2. Mecanum Procedure • wheels off the floor

The motorLF power port drives the front-left wheel. Its encoder port reads the shooter flywheel. Leave it connected. Pedro tracks motion with Pinpoint. Before resuming match use, verify positive shooter RPM in its normal direction with no game pieces loaded and the drive stopped. Stop immediately for zero or negative readings.

Support the chassis securely. Check hardware names against the active configuration. Left and right are from the robot's perspective facing forward.

| Position | Biobuzz name | Old direction |
| --- | --- | --- |
| Front left | motorLF | Reverse |
| Back left | motorLB | Reverse |
| Front right | motorRF | Forward |
| Back right | motorRB | Forward |

- [ ] Submit the names. Continue can spin a wheel. Compare each wheel to the animation. If the wrong corner moves, stop and fix the mapping. If the correct wheel spins backwards, report that to AutoTune.
- [ ] Save the Java tab as MecanumConfig. Update the matching section in Constants.java, preserving its field name. Rebuild and deploy. Lower the stopped robot to the floor.
- [ ] Tests → Driving Test. At low power confirm forward, left and turning. Fix unexpected motion before continuing. [Mecanum instructions](https://pedropathing.com/docs/pathing/tuning/drivetrain/mecanum)

## 3. Pinpoint Procedure • manual movement

- [ ] Verify device name odo and actual pod model. Old code assumes goBILDA Four Bar. Check sticker up, forward pod in X, sideways pod in Y, Control Hub I2C port 1–3. Keep the robot still during initialization.
- [ ] Submit the device name and pod type. For custom pods only, push forward the exact distance entered for resolution and stop the OpMode.
- [ ] Start the forward identification step, push straight forward, then stop the OpMode.
- [ ] Continue to strafe identification, push straight LEFT, then stop the OpMode.
- [ ] Continue to offsets, rotate 180° counterclockwise viewed from above around the robot center, then stop the OpMode. Keep the center over a mark.
- [ ] Save the Java tab as PinpointConfig. Update Constants.java, rebuild and deploy. [Pinpoint instructions](https://pedropathing.com/docs/pathing/tuning/localization/pinpoint)
- [ ] Tests → Localization Test. From zero heading, drive slowly 24 inches forward. Expect X near +24, Y near zero. Reset to the original pose and repeat 24 inches left. Expect Y near +24, X near zero. Turn in place counterclockwise. Heading should increase and X/Y should stay near the starting point. Record actual readings below.
- [ ] Stop here if wrong. Swapped axes suggest pod connections, wrong signs suggest directions, wrong scale suggests pod model or slipping, and translation during turning suggests offsets or a shifting pivot. Fix and retest. [Localization setup](https://pedropathing.com/docs/pathing/tuning/localization)

## 4. Foresight Procedure • powered motion

- [ ] Verify ForesightTuner uses the updated Pinpoint and mecanum settings. Clear space ahead, to the left, behind and around the robot. Allow extra room for coasting. Reposition only between completed runs when stopped.
- [ ] Run forward velocity, then strafe velocity. Expect coast beyond the entered distance.
- [ ] Run forward deceleration, then strafe deceleration.
- [ ] Run heading braking, then heading tuning. Expect spinning.
- [ ] Run forward braking, then strafe braking. The robot makes repeated out-and-back trips at different powers. Wait for the procedure to finish.
- [ ] Run forward translation, then strafe translation. Expect roughly 12–24 inches of motion per test.
- [ ] Save the Java tab as ForesightConfig. Update Constants.java. [Foresight instructions](https://pedropathing.com/docs/pathing/tuning/foresight)

## 5. Verify and hand off

- [ ] After replacing the null foresightConfig declaration, rebuild and deploy. The follower and [Tests](https://pedropathing.com/docs/pathing/tuning/test) pick it up automatically.
- [ ] Tests → Line Test. Mark the start and target. Choose a distance that fits with clearance. It repeats until STOP. Film three returns and measure actual error from the start mark each time. Run Curve Test only if the entire path fits. Stop for growing drift or oscillation.
- [ ] Send the complete Constants.java and Tuning.java, the three generated Java blocks, test video and this log to the programmer. Save the tuned Constants.java in a separate commit and record the battery voltage and test conditions. Switching back to Coman restores the old tuning.

| Measurement | Actual result |
| --- | --- |
| Battery voltage, tile type, pod model | |
| Forward 24 in — X, Y, heading | |
| Left 24 in — X, Y, heading | |
| In-place turn — X, Y, heading | |
| Line distance and three return errors | |
| Curve behavior and any faults | |
