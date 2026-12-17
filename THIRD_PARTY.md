# Software and sources

The versions below describe the Linux build used for verification. The Maven files declare Java dependencies. CMake locates native libraries. The repository distributes source and no dependency binaries. The project license covers the authors' code. Review the upstream terms before redistributing a compiled application.

| Software | Version used | Role and upstream reference |
|---|---|---|
| OpenJDK | 17.0.21.1 | [Java and JNI](https://openjdk.org/projects/jdk/17/) |
| Apache Maven | 3.8.7 | [Java build](https://maven.apache.org/), [Surefire](https://maven.apache.org/surefire/maven-surefire-plugin/) 3.1.2, [AntRun](https://maven.apache.org/plugins/maven-antrun-plugin/) 3.1.0, [Dependency Plugin](https://maven.apache.org/plugins/maven-dependency-plugin/) 3.6.1 |
| Eclipse RDF4J | 5.3.2 | [Repository, SPARQL and SHACL](https://rdf4j.org/about/) |
| ELK | 0.6.0 | [OWL EL classification](https://github.com/liveontologies/elk-reasoner) |
| OWL API | 5.1.20 | [Ontology access](https://github.com/owlcs/owlapi) |
| Jackson Databind | 2.21.0 | [JSON](https://github.com/FasterXML/jackson-databind) |
| Apache Commons | IO 2.22.0 and Lang 3.18.0 | [I/O](https://commons.apache.org/proper/commons-io/) and [Java utilities](https://commons.apache.org/proper/commons-lang/) |
| SLF4J | 1.7.36 | [Java logging facade and JDK logging adapter](https://www.slf4j.org/) |
| JUnit Jupiter | 5.10.0 | [Java tests](https://junit.org/junit5/docs/5.10.0/user-guide/) |
| Open CASCADE Technology | 7.9.3 | [Geometry and STEP transfer](https://github.com/Open-Cascade-SAS/OCCT), [license and exception](https://github.com/Open-Cascade-SAS/OCCT/wiki/license) |
| Qt | 5.15.15 | [Core, GUI, Widgets, Network, OpenGL and Test](https://doc.qt.io/qt-5/), [licensing](https://www.qt.io/development/open-source-lgpl-obligations) |
| CMake and GCC | 4.4.5 and 15.3.0 | [CMake and CTest](https://cmake.org/), [GCC](https://gcc.gnu.org/) |
| OpenGL and Xvfb | system packages | [Graphics API](https://www.opengl.org/), [virtual display for tests](https://www.x.org/releases/current/doc/man/man1/Xvfb.1.xhtml) |
| Python | 3.11.18 | [Monte Carlo driver](https://www.python.org/) |
| OCP | 7.9.3.1 | [Python bindings for OCCT](https://github.com/CadQuery/OCP) |
| NumPy | 2.4.6 | [Sampling and linear algebra](https://numpy.org/citing-numpy/) |

The commands use [Ubuntu](https://ubuntu.com/) 24.04, [Bash](https://www.gnu.org/software/bash/), [Git](https://git-scm.com/), [conda](https://docs.conda.io/) [conda-forge](https://conda-forge.org/) and [flock from util-linux](https://github.com/util-linux/util-linux). For the exact Java runtime dependencies of a build, inspect `Infrastructure/target/classpath.txt`. The output contains local paths. For native package builds use `conda list`.

Public dataset references are in [Evaluation](Evaluation). Check the terms of each dataset separately.
