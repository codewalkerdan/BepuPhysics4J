package com.codewalker.bepu.physics.constraints;

/** Force limit and damping of a velocity motor. Port of BepuPhysics.Constraints.MotorSettings. */
public final class MotorSettings {
    public float maximumForce;
    /** Damping of the motor; larger values make the motor stiffer. Softness is its inverse. */
    public float damping;

    public MotorSettings() {
    }

    /** @param maximumForce maximum force the motor can apply; @param softness inverse of damping (0 = rigid). */
    public MotorSettings(float maximumForce, float softness) {
        this.maximumForce = maximumForce;
        setSoftness(softness);
    }

    public float getSoftness() {
        return 1f / damping;
    }

    public void setSoftness(float value) {
        damping = value <= 0 ? Float.MAX_VALUE : 1f / value;
    }

    public MotorSettings set(MotorSettings other) {
        maximumForce = other.maximumForce;
        damping = other.damping;
        return this;
    }

    public static boolean validate(MotorSettings s) {
        return s.maximumForce >= 0 && s.damping >= 0 && !Float.isNaN(s.maximumForce + s.damping);
    }

    @Override
    public String toString() {
        return "MotorSettings(maximumForce=" + maximumForce + ", damping=" + damping + ")";
    }
}
