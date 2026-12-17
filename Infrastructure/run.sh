#!/usr/bin/env bash
set -euo pipefail
umask 077
root=$(cd "$(dirname "$0")/.." && pwd)
# Builds take the exclusive lock. Independent readers can run concurrently.
exec 9<"$root"
flock -s 9
usage() {
    echo 'Usage: run.sh import MODEL.step MODEL.trig
       run.sh validate UC1|UC2|UC3 MODEL.trig OUT [--plastic]
       run.sh query MODEL.trig OUT QUERY.rq [QUERY.rq ...]
       run.sh viewer MODEL.step [MODEL.step ...]' >&2
    exit 2
}
mode=${MODE:-B3}
[[ $mode =~ ^B[0-3]$ ]] || usage
lib="$root/Infrastructure/target"
[[ -s $lib/classpath.txt ]] || { echo 'Run Infrastructure/build.sh first' >&2; exit 1; }
java_cmd=(java "-Xmx${BREP_HEAP:-6g}" -Xss4m "-Djava.library.path=$root/BrepSPARQL/target/native"
    -cp "$lib/classes:$(cat "$lib/classpath.txt")")
package=com.example.pipeline
action=${1:-}
[[ $# -ge 2 ]] || usage
shift
require_new_directory() {
    [[ ! -e $1 && ! -L $1 ]] || { echo "Use a new output directory: $1" >&2; exit 1; }
}
case "$action" in
    import)
        [[ $# == 2 ]] || usage
        [[ ! -e $2 && ! -L $2 ]] || { echo "Output already exists: $2" >&2; exit 1; }
        exec "${java_cmd[@]}" "$package.StepToRdfConverter" "$@";;
    validate)
        [[ $# == 3 || ( $# == 4 && $1 == UC1 && $4 == --plastic ) ]] || usage
        [[ $1 =~ ^UC[123]$ ]] || usage
        require_new_directory "$3"
        exec "${java_cmd[@]}" "$package.Validate" "$root/UseCases/$1" "$2" "$3" "$mode" "${@:4}";;
    query)
        [[ $# -ge 3 ]] || usage
        require_new_directory "$2"
        exec "${java_cmd[@]}" "$package.RunQueries" "$1" "$2" "$mode" "${@:3}";;
    viewer)
        [[ -x "$root/build/viewer/CadValidator" ]] || { echo 'Build Viewer first' >&2; exit 1; }
        state=$(mktemp -d)
        "${java_cmd[@]}" "$package.ModelServer" "$root/UseCases/UC3" "$state/endpoint" "$@" &
        server=$!
        cleanup() {
            kill "$server" 2>/dev/null || true
            wait "$server" 2>/dev/null || true
            rm -f "$state/endpoint" "$state/endpoint.pending"
            rmdir "$state"
        }
        trap cleanup EXIT
        until [[ -s "$state/endpoint" ]]; do
            if ! kill -0 "$server" 2>/dev/null; then wait "$server"; exit 1; fi
            sleep 0.2
        done
        CADVAL_RDF_REPOSITORY=$(cat "$state/endpoint") CADVAL_DATASET_LABEL='RDF4J / B3 / UC3' \
            "$root/build/viewer/CadValidator";;
    *) usage;;
esac
