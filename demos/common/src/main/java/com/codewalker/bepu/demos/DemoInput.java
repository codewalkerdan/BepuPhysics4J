package com.codewalker.bepu.demos;

/**
 * Held keys a scene can read in {@link DemoScene#update}, set by the viewer every frame: W/S, A/D, left Shift and B.
 * Scenes that drive something with them say so through {@link DemoScene#usesDrivingKeys()}, and the viewer then stops
 * moving the free camera with WASD.
 */
public final class DemoInput {
    public boolean forward, backward, left, right, boost, brake;

    /** Sets every key state at once. */
    public void set(boolean forward, boolean backward, boolean left, boolean right, boolean boost, boolean brake) {
        this.forward = forward;
        this.backward = backward;
        this.left = left;
        this.right = right;
        this.boost = boost;
        this.brake = brake;
    }
}
