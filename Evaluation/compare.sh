#!/usr/bin/env bash
set -euo pipefail
umask 077
if [[ $# -lt 3 || $# -gt 4 || ! $1 =~ ^UC[123]$ ||
      ( $# == 4 && ( $1 != UC1 || $4 != --plastic ) ) ]]; then
    echo 'Usage: compare.sh UC1|UC2|UC3 MODEL.step NEW_DIRECTORY [--plastic]' >&2
    exit 2
fi
root=$(cd "$(dirname "$0")/.." && pwd)
# Builds take the exclusive lock. Independent readers can run concurrently.
exec 9<"$root"
flock -s 9
run="$root/Infrastructure/run.sh"
out=$3
mkdir -- "$out"
sha256sum < "$2" > "$out/input.sha256"
"$run" import "$2" "$out/model.trig"
for mode in B0 B1 B2 B3; do
    MODE=$mode "$run" validate "$1" "$out/model.trig" "$out/$mode" "${@:4}"
    MODE=$mode "$run" query "$out/$mode/features.trig" "$out/$mode/select" "$root/UseCases/$1/query.rq"
done
java "-Xmx${BREP_HEAP:-6g}" -cp "$(cat "$root/Infrastructure/target/classpath.txt")" \
    "$root/Evaluation/Agreement.java" "$out" | tee "$out/agreement.txt"
