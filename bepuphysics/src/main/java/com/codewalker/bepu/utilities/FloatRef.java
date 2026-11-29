package com.codewalker.bepu.utilities;

/** Mutable float holder standing in for C# {@code ref float} parameters in callbacks. */
public final class FloatRef {
    public float value;

    public FloatRef() {
    }

    public FloatRef(float value) {
        this.value = value;
    }
}
