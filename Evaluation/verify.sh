#!/usr/bin/env bash
# Build and evaluate generated solids. The caller chooses where to retain outputs.
set -euo pipefail
umask 077
if [[ $# != 1 ]]; then echo 'Usage: verify.sh NEW_DIRECTORY' >&2; exit 2; fi
root=$(cd "$(dirname "$0")/.." && pwd)
out=$1
mkdir -- "$out"
out=$(cd "$out" && pwd)
cd "$root"
Infrastructure/build.sh > "$out/maven.log" 2>&1 || { tail -50 "$out/maven.log"; exit 1; }
# Builds take the exclusive lock. Independent readers can run concurrently.
exec 9<"$root"
flock -s 9
cmake -S Evaluation -B build/examples -DCMAKE_BUILD_TYPE=Release
cmake --build build/examples --parallel "${BUILD_JOBS:-2}"
build/examples/examples "$out/models" > "$out/generator.log"
check() {
    local uc=$1 part=$2
    shift 2
    echo "$uc / $part"
    Evaluation/compare.sh "$uc" "$out/models/$part.step" "$out/$part" "$@" \
        > "$out/$part.log" 2>&1 || { tail -30 "$out/$part.log"; exit 1; }
    cat "$out/$part/agreement.txt"
}
for model in plain marked; do check UC1 "$model" --plastic; done
for model in thin change regular; do check UC2 "$model"; done
for model in short limit tall; do check UC3 "$model"; done
cp=$(cat Infrastructure/target/classpath.txt)
javac -cp "$cp" -d "$out/checks" Evaluation/Agreement.java Evaluation/ExampleChecks.java
java -cp "$out/checks:$cp" ExampleChecks "$out"
