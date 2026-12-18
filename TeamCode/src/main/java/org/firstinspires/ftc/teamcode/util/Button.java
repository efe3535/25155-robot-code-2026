package org.firstinspires.ftc.teamcode.util;

/**
 * Tracks one gamepad button so you can act once per press instead of every loop it's held.
 *
 *   private final Button b = new Button();
 *   ...
 *   b.update(gamepad2.b);       // once per loop, before checking it
 *   if (b.pressed()) intake.rotateDegrees(90);
 */
public class Button {
    private boolean down, wasDown;

    public void update(boolean isDown) {
        wasDown = down;
        down = isDown;
    }

    /** True only in the loop the button went down. */
    public boolean pressed() {
        return down && !wasDown;
    }

    /** True only in the loop the button came back up. */
    public boolean released() {
        return !down && wasDown;
    }

    /** True every loop the button is down. */
    public boolean held() {
        return down;
    }
}
