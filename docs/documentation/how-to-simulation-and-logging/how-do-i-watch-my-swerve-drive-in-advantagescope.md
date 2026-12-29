---
description: Drag your swerve drive's sources into AdvantageScope's Swerve tab.
icon: arrows-up-down-left-right
---

# How do I watch my swerve drive in AdvantageScope?

AdvantageScope's **Swerve** tab draws your robot from above, with an arrow on each wheel. It stays empty until you drag your drive's values into **Sources**.

**Before you begin:** run your robot code, on the robot or in simulation. In AdvantageScope, choose **File > Connect to Robot** or **File > Connect to Simulator**.

<figure><img src="../.gitbook/assets/advantagescope-swerve-tab.gif" alt="In AdvantageScope, a Swerve tab is added and Mechanisms, swerve, states is opened in the sidebar. states/current, states/desired and gyro are dragged into Sources one at a time, and Max Speed is set. Red and blue arrows then follow the wheels as the robot drives and turns."><figcaption><p>Setting up the Swerve tab with a simulated robot.</p></figcaption></figure>

1. Click **+** at the top right, then choose **Swerve**.
2. In the sidebar, open **Mechanisms > swerve > states**. `swerve` is the name you gave the drive in `withTelemetry`, so yours may be different.
3. Drag `current` into **Sources**. Red arrows show what each wheel is doing.
4. Drag `desired` into **Sources**. Blue arrows show what each wheel is told to do.
5. Drag `gyro`, from **Mechanisms > swerve**, into **Sources**. The drawing now turns with your robot.
6. Set **Max Speed** to your robot's top speed in meters per second, so the arrows are a good length.

**Check it:** drive the robot. The red arrows follow the blue ones. A small gap while the wheels turn is normal.

## If it did not work

* **You can't find `swerve` in the sidebar.** Check that AdvantageScope is connected, and that your code calls the drive's `updateTelemetry()` every loop.
* **The value won't drop.** Drag the whole `current` or `desired` row, not a value inside it.
* **There are no arrows.** The robot has to be enabled and driving. If the arrows are tiny, lower **Max Speed**.
* **The arrows are on the wrong wheels.** AdvantageScope expects front left, front right, back left, back right. Give `SwerveDriveConfig` your modules in that order.
* **Red stays away from blue.** The wheels aren't reaching their targets. See [How do I tune a swerve drive?](../how-to-tuning/live-tuning/swerve-drive.md)
