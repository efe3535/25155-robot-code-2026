package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver.LayerHeight;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;

/**
 * The LED strip, through a goBILDA Prism RGB LED Driver on I2C named "prism" in the robot configuration.
 *
 * Every change is an I2C write, which slows the loop, so a pattern is only sent when it differs from
 * the one already showing: calling setSolid(RED) every loop costs nothing after the first.
 *
 * LEDs are optional: if "prism" isn't in the configuration, every method does nothing and isConnected()
 * is false, so the rest of the robot still runs.
 */
@Configurable
public class Leds {
    /** 0-100. */
    public static int BRIGHTNESS = 60;

    private final GoBildaPrismDriver prism;
    private String showing = "";

    public Leds(HardwareMap hardwareMap) {
        prism = hardwareMap.tryGet(GoBildaPrismDriver.class, "prism");
    }

    /** Called by Robot every loop. Nothing to do: the Prism runs its animations on its own. */
    public void update() {
    }

    public boolean isConnected() {
        return prism != null;
    }

    /** One steady color on every LED. */
    public void setSolid(Color color) {
        show("solid " + color, () -> new PrismAnimations.Solid(color));
    }

    /** Short runs of this color chasing along an otherwise dark strip. */
    public void setChaser(Color color) {
        show("chaser " + color, () -> new PrismAnimations.Snakes(4, 4, color));
    }

    /** Flashes between two colors; periodMs is one full on-off cycle. */
    public void setBlink(Color on, Color off, int periodMs) {
        show("blink " + on + " " + off + " " + periodMs, () -> new PrismAnimations.Blink(on, off, periodMs));
    }

    /**
     * Fades smoothly back and forth between two colors: as one dims the other brightens. periodMs is one
     * full cycle.
     */
    public void setPulse(Color a, Color b, int periodMs) {
        show("pulse " + a + " " + b + " " + periodMs, () -> new PrismAnimations.Pulse(a, b, periodMs));
    }

    public void off() {
        if (prism == null || showing.equals("off"))
            return;
        prism.clearAllAnimations();
        showing = "off";
    }

    /** What the LEDs are showing, for telemetry. */
    public String getShowing() {
        return prism == null ? "not connected (no \"prism\" in config)" : showing;
    }

    private interface AnimationFactory {
        PrismAnimations.AnimationBase create();
    }

    private static final LayerHeight[] LAYERS = {LayerHeight.LAYER_0, LayerHeight.LAYER_1};

    /** Replaces whatever is showing with these animations, the first at the bottom layer. */
    private void show(String description, AnimationFactory... layers) {
        if (prism == null || showing.equals(description))
            return;
        // Clear first so a layer left over from a previous pattern doesn't stay on top.
        prism.clearAllAnimations();
        for (int i = 0; i < layers.length; i++) {
            PrismAnimations.AnimationBase animation = layers[i].create();
            animation.setBrightness(BRIGHTNESS);
            prism.insertAndUpdateAnimation(LAYERS[i], animation);
        }
        showing = description;
    }
}
