package com.example.pipeline;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.util.logging.Logger;

/**
 * Detects the STEP Application Protocol version by reading the {@code FILE_SCHEMA}
 * declaration in the STEP file header (everything before {@code ENDSEC;}).
 *
 * <p>Only reads as many lines as needed — stops at {@code ENDSEC} or {@code DATA}.
 */
public class StepVersionDetector {

    private static final Logger LOG = Logger.getLogger(StepVersionDetector.class.getName());

    private StepVersionDetector() {}

    /**
     * Detect the AP version from the given STEP file.
     *
     * @param stepFile the STEP / STP file to inspect
     * @return the detected {@link StepApVersion}; never {@code null}
     */
    public static StepApVersion detect(File stepFile) {
        StringBuilder header = new StringBuilder();
        try (BufferedReader r = new BufferedReader(new FileReader(stepFile))) {
            String line;
            while ((line = r.readLine()) != null) {
                header.append(line).append(' ');
                String upper = line.trim().toUpperCase();
                if (upper.startsWith("ENDSEC") || upper.startsWith("DATA")) break;
            }
        } catch (IOException e) {
            LOG.warning("StepVersionDetector: could not read " + stepFile.getName() + ": " + e.getMessage());
            return StepApVersion.UNKNOWN;
        }

        String h = header.toString().toUpperCase();

        if (h.contains("AP242_MANAGED_MODEL_BASED_3D_ENGINEERING")
                || h.contains("\"AP242\"")
                || h.contains("'AP242'")) {
            return StepApVersion.AP242;
        }
        if (h.contains("AUTOMOTIVE_DESIGN")
                || h.contains("\"AP214\"")
                || h.contains("'AP214'")) {
            return StepApVersion.AP214;
        }
        if (h.contains("CONFIG_CONTROL_DESIGN")
                || h.contains("\"AP203\"")
                || h.contains("'AP203'")) {
            return StepApVersion.AP203;
        }

        LOG.warning("StepVersionDetector: could not determine AP version for "
                    + stepFile.getName() + " — defaulting to AP214");
        return StepApVersion.AP214;
    }
}
