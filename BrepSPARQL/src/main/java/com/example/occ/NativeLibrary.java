package com.example.occ;

import java.io.File;
import java.io.InputStream;
import java.nio.file.Files;
import java.nio.file.StandardCopyOption;

/** Load the query-geometry JNI library; loading creates no native model. */
final class NativeLibrary {
    private static final boolean LOADED;
    private static final Throwable LOAD_ERROR;

    static {
        boolean loaded = false;
        Throwable error = null;
        try {
            System.loadLibrary("occ_wrapper");
            loaded = true;
        } catch (UnsatisfiedLinkError unavailable) {
            try (InputStream input = NativeLibrary.class.getResourceAsStream("/native/libocc_wrapper.so")) {
                if (input == null) throw new UnsatisfiedLinkError("Native query library not found on classpath");
                File temporary = File.createTempFile("libocc_wrapper", ".so");
                temporary.deleteOnExit();
                Files.copy(input, temporary.toPath(), StandardCopyOption.REPLACE_EXISTING);
                System.load(temporary.getAbsolutePath());
                loaded = true;
            } catch (Throwable failure) {
                error = failure;
            }
        }
        LOADED = loaded;
        LOAD_ERROR = error;
    }

    private NativeLibrary() {}

    static void requireAvailable() {
        if (!LOADED) {
            UnsatisfiedLinkError failure = new UnsatisfiedLinkError(
                "Build libocc_wrapper.so from BrepSPARQL/CMakeLists.txt and place it on java.library.path");
            if (LOAD_ERROR != null) failure.initCause(LOAD_ERROR);
            throw failure;
        }
    }
}
