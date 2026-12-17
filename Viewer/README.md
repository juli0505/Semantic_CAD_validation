# Desktop viewer

After the [main build](../README.md), use the same environment to compile the Qt client and the tests.

```bash
cmake -S Viewer -B build/viewer -DCMAKE_BUILD_TYPE=Release
cmake --build build/viewer --parallel 3
xvfb-run -a ctest --test-dir build/viewer --output-on-failure
Infrastructure/run.sh viewer out-demo/models/tall.step out-demo/models/short.step
```

The example uses files from `Evaluation/verify.sh out-demo`. Substitute your own paths if needed. The interactive command needs a graphical desktop with OpenGL, such as WSLg. Supply multiple files with distinct names to compare models.

The Java process imports each model, classifies it and runs UC3 in B3. It serves local SELECT queries on a loopback port with a new URL for each session. The embedded server rejects SERVICE clauses and browser requests with an Origin header. The C++ client gets geometry and query results through RDF4J. Close the window to stop the server. The endpoint has no authentication. Run it on a trusted machine.

The graph panel samples triples. A missing node in the panel says nothing about the complete graph. The client highlights face and edge IRIs returned by the query. Edit the presets in [resources](resources) and rebuild to change the embedded catalog.
