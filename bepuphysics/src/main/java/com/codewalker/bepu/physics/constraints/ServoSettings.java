package com.codewalker.bepu.physics.constraints;

/** Speed and force limits of a servo constraint. Port of BepuPhysics.Constraints.ServoSettings. */
public final class ServoSettings {
    /** Maximum speed the servo may use to reach its target. */
    public float maximumSpeed;
    /** Speed the servo uses at least while the error is large enough to need it (avoids slow convergence near the goal). */
    public float baseSpeed;
    /** Maximum force the servo may apply. */
    public float maximumForce;

    public ServoSettings() {
        this(Float.MAX_VALUE, 0, Float.MAX_VALUE);
    }

    public ServoSettings(float maximumSpeed, float baseSpeed, float maximumForce) {
        this.maximumSpeed = maximumSpeed;
        this.baseSpeed = baseSpeed;
        this.maximumForce = maximumForce;
    }

    /** Unlimited speed and force: the servo acts like a regular spring constraint. */
    public static ServoSettings createDefault() {
        return new ServoSettings();
    }

    public ServoSettings set(ServoSettings other) {
        maximumSpeed = other.maximumSpeed;
        baseSpeed = other.baseSpeed;
        maximumForce = other.maximumForce;
        return this;
    }

    public static boolean validate(ServoSettings s) {
        return s.maximumSpeed >= 0 && s.baseSpeed >= 0 && s.maximumForce >= 0 && !Float.isNaN(s.maximumSpeed + s.baseSpeed + s.maximumForce);
    }

    @Override
    public String toString() {
        return "ServoSettings(maximumSpeed=" + maximumSpeed + ", baseSpeed=" + baseSpeed + ", maximumForce=" + maximumForce + ")";
    }
}
