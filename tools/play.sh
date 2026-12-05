#!/bin/bash
# Play a game built by tools/corpus.py: tools/play.sh <set>   (e.g. hotd, vcop)
#
# A corpus binary takes the extracted ROM folder, a title and a board number,
# and some sets need settings from corpus/<set>/env.txt as well. Without the
# board number it boots as an original Model 2, which on a CRX board runs the
# wrong coprocessor. This reads all of that from the corpus and runs the game.
#
# Anything already in the environment wins over env.txt, so
#   MODEL2_INPUT=coin1,start1 tools/play.sh hotd
# works as expected.
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/.." && pwd)
SET=${1:?usage: tools/play.sh <set>}
DIR=$ROOT/corpus/$SET
EXE=$ROOT/build_corpus/corpus/corpus_$SET

[ -x "$EXE" ] || { echo "no binary at $EXE - run tools/corpus.py first" >&2; exit 1; }
[ -d "$DIR/roms" ] || { echo "no extracted ROMs in $DIR/roms" >&2; exit 1; }

# Board and title from the corpus state; board numbers match corpus.py's BOARD_ARG.
read -r BOARD TITLE < <(python3 - "$ROOT/corpus/state.json" "$SET" <<'EOF'
import json, sys
rec = json.load(open(sys.argv[1])).get(sys.argv[2], {})
board = {"Model 2": 0, "2A-CRX": 1, "2B-CRX": 2, "2C-CRX": 3}.get(rec.get("board"), 0)
print(board, rec.get("desc") or sys.argv[2])
EOF
)

# Per-set settings, without overriding ones the caller set.
if [ -f "$DIR/env.txt" ]; then
    while IFS='=' read -r k v; do
        case "$k" in ''|\#*) continue ;; esac
        k=${k//[[:space:]]/}
        [ -z "${!k+x}" ] && export "$k=${v## }"
    done < "$DIR/env.txt"
fi

# Operator settings and bookkeeping survive between runs, per set.
# MODEL2_NVRAM= (empty) runs without them, for repeatable test runs.
export MODEL2_NVRAM="${MODEL2_NVRAM-$DIR/nvram}"

# On a Wayland session, talk to the compositor directly: SDL's X11 path goes
# through XWayland's GLX, which is broken on some drivers and kills the
# process with an X error before the first frame.
if [ -z "${SDL_VIDEODRIVER+x}" ] && [ -n "${WAYLAND_DISPLAY:-}" ]; then
    export SDL_VIDEODRIVER=wayland
fi

# The lifted code recurses as deeply as the guest does.
ulimit -s unlimited 2>/dev/null || ulimit -s "$(ulimit -H -s)"

exec "$EXE" "$DIR/roms" "$TITLE" "$BOARD"
