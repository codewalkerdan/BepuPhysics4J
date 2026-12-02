package com.codewalker.bepu.demos;

import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.utilities.Vector3;

/** A renderer independent demo scene. Port of the idea of bepu's Demos.Demo. */
public abstract class DemoScene {
    public abstract String name();

    /** Camera start position and look-at target. */
    public Vector3 cameraPosition() {
        return new Vector3(0, 10, 30);
    }

    public Vector3 cameraTarget() {
        return new Vector3(0, 3, 0);
    }

    /** Creates the simulation for this scene; override to customize callbacks or solver settings. */
    public Simulation createSimulation() {
        return Simulation.create(new DemoCallbacks.NarrowPhase(), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(8, 1));
    }

    /** Fills the simulation with bodies and statics. */
    public abstract void initialize(Simulation simulation);

    /** Called before every fixed timestep. */
    public void update(Simulation simulation, float dt) {
    }

    /** Keys held in the viewer; the harness keeps this up to date, scenes read it in {@link #update}. */
    protected DemoInput input = new DemoInput();

    void setInput(DemoInput input) {
        this.input = input;
    }

    /** True while the scene uses WASD/Shift/B itself (to drive a vehicle); the free camera then ignores them. */
    public boolean usesDrivingKeys() {
        return false;
    }

    /** Called when the control toggle key (C) is pressed. */
    public void toggleControl() {
    }

    /**
     * If the camera should chase something, writes the point it looks over and the direction that something faces,
     * and returns true; the harness then keeps the camera behind it.
     */
    public boolean cameraFollowTarget(Vector3 anchor, Vector3 heading) {
        return false;
    }

    /** Extra control help for this scene, or null. */
    public String controlsText() {
        return null;
    }
}
