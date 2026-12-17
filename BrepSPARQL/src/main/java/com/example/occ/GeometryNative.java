package com.example.occ;
/** Query/model owners own native lifetimes. Object addresses returned by describe are borrowed. */
public final class GeometryNative {
    static {NativeLibrary.requireAvailable();if(version()!=4)throw new UnsatisfiedLinkError("Rebuild the shared query-geometry JNI runtime (ABI 4)");}
    private GeometryNative(){}
    static native long create(GeometryDataset source,String graph);
    static native String describe(long model,boolean fingerprints);
    static native String report(long model);
    static native void writeModel(long model,String path);
    static native void destroy(long model);
    static native String evaluate(String operation,long[] owners,String[] identifiers,double factor);
    static native String evaluateWithFacts(String operation,long[] owners,String[] identifiers,double factor);
    /** Paper B1-B3 only: collectFacts as evaluateWithFacts; reuseIntermediates enables the B1 reuse of computed points. */
    static native String evaluateWithOptions(String operation,long[] owners,String[] identifiers,double factor,
                                             boolean collectFacts,boolean reuseIntermediates);
    private static native int version();
    public static native long liveModels();
    public static native long createdModels();
}
