#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
# Keep an active run from seeing a partially replaced classpath or JNI library.
exec 9<.
flock -xn 9 || { echo 'A build or query is using this checkout. Finish it before rebuilding.' >&2; exit 1; }
mvn "$@" -Pnative package org.apache.maven.plugins:maven-dependency-plugin:3.6.1:build-classpath \
    -Dmdep.outputFile=target/classpath.txt
test -s Infrastructure/target/classpath.txt
