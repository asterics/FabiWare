#!/bin/sh
# Runs the tests which do not need any hardware (needs g++ and python3; tests of the WebGUI need node)
cd "$(dirname "$0")/.." || exit 1
OUT=$(mktemp -d) && trap 'rm -rf "$OUT"' EXIT
set -e
FLAGS="-std=c++17 -g -fsanitize=address,undefined -Wall -Wextra"
JOBS=$(nproc 2>/dev/null || echo 2)

# settings which are defined in main.cpp, needed by the simulator
{ sed -n '/^const struct ProfileSettings defaultProfileSettings/,/^};/p' src/main.cpp; sed -n '/^struct GlobalSettings globalSettings/,/^};/p' src/main.cpp; } > "$OUT/defaults.inc"

python3 scripts/pack_webgui.py "$OUT"      # web GUI which is hosted by the device

# simulator: firmware logic with replaced hardware drivers; files are compiled in parallel
SOURCES="test/host/simulator.cpp src/commands.cpp src/parser.cpp src/reporting.cpp src/eeprom.cpp src/actions.cpp src/modes.cpp src/tone.cpp src/pairings.cpp src/console.cpp src/webserver.cpp src/dns.cpp src/accesspoint.cpp src/input/inputs.cpp src/input/triggers.cpp src/input/sources.cpp"
echo "$SOURCES" | tr ' ' '\n' | xargs -P "$JOBS" -I{} sh -c \
  'g++ $1 -Wno-unused-parameter -Wno-sign-compare -DFABI -Itest/host/stubs -I"$2" -c -o "$2/$(basename "$3" .cpp).o" "$3"' sh "$FLAGS" "$OUT" {}
g++ $FLAGS -o "$OUT/simulator" "$OUT"/*.o

# trigger engine
g++ $FLAGS -o "$OUT/test_triggers" test/host/test_triggers.cpp src/input/inputs.cpp src/input/triggers.cpp
"$OUT/test_triggers"

# force sensor
g++ $FLAGS -Wno-unused-parameter -DFABI -Itest/host/stubs -o "$OUT/test_force" test/host/test_force.cpp src/sensors/Force_NAU7802.cpp
"$OUT/test_force"

if [ -n "$KEEP_SIMULATOR" ]; then cp "$OUT/simulator" "$KEEP_SIMULATOR"; fi
if command -v node >/dev/null; then SIMULATOR="$OUT/simulator" node --test --no-warnings test/webgui/*.mjs; else echo "node not found: tests of the WebGUI skipped"; fi
