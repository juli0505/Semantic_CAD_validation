# Semantic CAD validation

[Extended paper](https://juli0505.github.io/Semantic_CAD_validation/BrepSPARQL_%28extended_version%29.pdf) · [Software citation (BibTeX)](docs/BrepSPARQL.bib)

BrepSPARQL lets SPARQL queries measure CAD geometry using entity IRIs. The importer reads STEP, classifies the model with ELK and stores a typed geometry literal in RDF. RDF4J resolves each entity to its geometry. Open CASCADE Technology (OCCT) evaluates the geometric operations.

![BrepSPARQL showing two query results, the highlighted tubes on NIST FTC06 and a sample of the RDF graph](Viewer/resources/nist-ftc06.png)

*The [viewer](Viewer/README.md) highlights the two tubes that UC3 detects on the NX export of NIST FTC06.*

```mermaid
flowchart LR
    STEP[STEP file] -->|supplies geometry and PMI| I[Importer]
    O[Ontologies] -->|supply axioms| C[ELK and property chains]
    I -->|provides RDF statements| C
    C -->|adds classes and relations| G[(RDF4J)]
    I -->|stores geometry literal| G
    U[Use cases] -->|supply rules and constraints| G
    G -->|evaluates function calls| B[BrepSPARQL]
    B -->|calls through JNI| K[OCCT kernel]
    V[Qt viewer] -->|issues SELECT queries| G
    G -->|returns geometry and rows| V
    V -->|builds display shapes with| K
    STEP -->|supplies independent input| D[Direct OCCT reader]
```

| Directory | Role |
|---|---|
| [BrepSPARQL](BrepSPARQL) | Query rewrite, functions, reasoning, JNI and C++ kernel |
| [Infrastructure](Infrastructure) | STEP import, ELK, RDF4J, SHACL rules and validation |
| [Ontologies](Ontologies) | Vocabularies and classification axioms |
| [UseCases](UseCases) | Tube stability, material markings and wall thickness transitions |
| [Viewer](Viewer) | Desktop client and query presets |
| [Baseline](Baseline) | Direct STEP measurements and a Monte Carlo experiment |
| [Evaluation](Evaluation) | Repeatable examples, comparison scripts and historical measurements |

## Build on Linux or WSL2

Use a Linux filesystem with [conda](https://docs.conda.io/projects/conda/en/stable/user-guide/install/linux.html) available. These commands target Ubuntu 24.04 on x86-64. The first build needs access to conda-forge and Maven Central. [Software versions and citations](THIRD_PARTY.md) lists the versions we tested.

```bash
sudo apt-get update
sudo apt-get install git openjdk-17-jdk maven build-essential libgl-dev xvfb xauth util-linux
git clone https://github.com/juli0505/Semantic_CAD_validation.git
cd Semantic_CAD_validation
conda create -n brepsparql -c conda-forge --strict-channel-priority \
    python=3.11 cmake=4.4.5 cxx-compiler=2.0 'occt=7.9.3=all_*' qt-main=5.15.15
conda activate brepsparql
export JAVA_HOME="$(dirname "$(dirname "$(readlink -f "$(command -v javac)")")")"
export CMAKE_PREFIX_PATH="$CONDA_PREFIX"
Infrastructure/build.sh
```

Repeat the activation and exports in each new shell. Run `Infrastructure/build.sh clean` after an upgrade, a move or a change to native dependencies. Maven and CMake store absolute paths.

## Try it without your own data

```bash
Evaluation/verify.sh out-demo
cat out-demo/tall/agreement.txt
cat out-demo/tall/B3/summary.json
```

The script generates eight STEP parts locally, checks their volumes and runs the three use cases in B0 through B3. The 26 mm tube must yield one violation with a margin of -2 mm. See [expected results](Evaluation) for the other parts and [Viewer](Viewer) for the optional desktop build and C++ tests.

## Check your own part

Use a new path for each output. No CAD files are included.

```bash
mkdir out
Infrastructure/run.sh import /path/to/part.step out/part.trig
Infrastructure/run.sh validate UC3 out/part.trig out/uc3
Infrastructure/run.sh query out/uc3/features.trig out/answers UseCases/UC3/query.rq
```

Read `out/uc3/report.ttl` for SHACL results, `out/uc3/summary.json` for counts and timings, and `out/answers/1.srx` for SELECT rows. A query with no rows does not establish that the model is safe. Check feature coverage, warnings and the [limits of each check](UseCases).

For larger models, set `BREP_HEAP` to a Java heap size such as `12g`. Leave memory for OCCT. Process trusted models and queries only. Keep graphs, reports and logs private because they contain geometry, identifiers or measurements.

The project source uses the [MIT license](LICENSE). See [CITATION.cff](CITATION.cff) for attribution.
