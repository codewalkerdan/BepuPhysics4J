package com.codewalker.bepu.demos;

/**
 * Held keys a scene can read in {@link DemoScene#update}, set by the viewer every frame: W/S, A/D, left Shift, B and
 * Space. Scenes that drive something with them say so through {@link DemoScene#usesDrivingKeys()}; the viewer then
 * stops moving the free camera with WASD and Space jumps instead of pausing.
 */
public final class DemoInput {
    public boolean forward, backward, left, right, boost, brake, jump;

    /** Sets every key state except {@link #jump} at once. */
    public void set(boolean forward, boolean backward, boolean left, boolean right, boolean boost, boolean brake) {
        this.forward = forward;
        this.backward = backward;
        this.left = left;
        this.right = right;
        this.boost = boost;
        this.brake = brake;
    }
}
