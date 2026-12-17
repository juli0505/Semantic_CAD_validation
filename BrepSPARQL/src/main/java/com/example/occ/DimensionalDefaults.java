package com.example.occ;

/** An absent tolerance contributes no variation and adds no constraint to other dimensions. */
record DimensionalDefaults(double halfWidthMm, String basis, String process, String material, String source) {
    static final DimensionalDefaults UNSPECIFIED = new DimensionalDefaults(Double.NaN, "source-only", "", "", "");
}
