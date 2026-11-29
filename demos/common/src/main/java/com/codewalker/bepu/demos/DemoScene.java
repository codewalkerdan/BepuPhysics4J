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
}
