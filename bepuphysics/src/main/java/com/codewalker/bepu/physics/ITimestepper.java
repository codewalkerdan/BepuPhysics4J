package com.codewalker.bepu.physics;

/** Defines the order of stages in a simulation timestep. Port of BepuPhysics.ITimestepper. */
public interface ITimestepper {
    void timestep(Simulation simulation, float dt);
}
