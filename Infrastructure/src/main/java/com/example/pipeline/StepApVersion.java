package com.example.pipeline;

/**
 * STEP Application Protocol version detected from the file header.
 *
 * <p>Detected from {@code FILE_SCHEMA} in the STEP header section:
 * <ul>
 *   <li>{@code AUTOMOTIVE_DESIGN} → {@link #AP214}</li>
 *   <li>{@code AP242_MANAGED_MODEL_BASED_3D_ENGINEERING} → {@link #AP242}</li>
 *   <li>{@code CONFIG_CONTROL_DESIGN} → {@link #AP203}</li>
 *   <li>anything else → {@link #UNKNOWN}</li>
 * </ul>
 */
public enum StepApVersion {
    AP203,
    AP214,
    AP242,
    UNKNOWN;

    /** Returns the string used as the {@code brepp:stepApVersion} literal in the RDF graph. */
    public String label() {
        return switch (this) {
            case AP203   -> "AP203";
            case AP214   -> "AP214";
            case AP242   -> "AP242";
            case UNKNOWN -> "UNKNOWN";
        };
    }
}
