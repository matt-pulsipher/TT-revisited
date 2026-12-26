#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
# A source release includes both engines. Clones track them independently.
if [ -e .git ]; then
    git submodule update --init --depth 1 -- engine/gt4r engine/gt3r
elif [ ! -f engine/gt3r/CMakeLists.txt ] || [ ! -f engine/gt4r/CMakeLists.txt ]; then
    echo "Missing engines. Use a Git clone or the TT source bundle with both engines." >&2
    exit 1
fi
survey="$PWD/tools/Survey.cmake"
case "$(uname -s)" in
    MINGW*|MSYS*) survey="$(cygpath -m "$survey")" ;;
esac
cmake -S engine/gt4r -B build -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PROJECT_GT4Revisited_INCLUDE="$survey" \
    -DGT4R_BUILD_TOOLS=OFF -DGT4R_BUILD_TESTS=OFF "$@"
