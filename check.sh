#!/bin/bash
#
# Exercise 3 - self check. Don't modify (the tests use their own copy).
#
#   ./check.sh                          your Bug1 and Bug2 on every arena in arenas/, each with
#                                       both beacon orders (the key as beacon 0, and the goal as beacon 0)
#   ./check.sh run   ROBOT MAP [ORDER]  one run without the window; prints the result
#   ./check.sh watch ROBOT MAP [ORDER]  one run in the ARGoS window
#
# ROBOT is bug1 or bug2 (compile first: ./compile_ws.sh).
# MAP is an arena file, e.g. arenas/locked_room.map
# ORDER is key_first, goal_first or random (default: random)
#
set -uo pipefail
cd "$(dirname "$0")"

TIME_LIMIT=900          # s: a run ends after 15 minutes
OUT=build/check

robot_tag() {
   case "$1" in
      bug1) echo "controller_bug1" ;;
      bug2) echo "controller_bug2" ;;
      *) echo "unknown robot '$1' (bug1 or bug2)" >&2; exit 2 ;;
   esac
}

# write_argos ROBOT MAP ORDER NAME GUI(0|1): writes $OUT/NAME.argos
write_argos() {
   local robot=$1 map=$2 order=$3 name=$4 gui=$5 tag seed=1
   tag=$(robot_tag "$robot") || exit 2
   [ "$order" = random ] && seed=$((RANDOM + 1))   # a new beacon order every time
   local vis="<visualization />"
   if [ "$gui" = 1 ]; then
      vis="<visualization>
    <qt-opengl show_boundary=\"false\" autoplay=\"true\">
      <user_functions library=\"build/lib/libex3_loop_functions\" label=\"ex3_qt_user_functions\" />
      <camera><placements>
        <placement index=\"0\" position=\"0,0,4.2\" look_at=\"0,0,0\" up=\"0,1,0\" lens_focal_length=\"30\" />
      </placements></camera>
    </qt-opengl>
  </visualization>"
   fi
   mkdir -p "$OUT"
   cat > "$OUT/$name.argos" <<EOF
<?xml version="1.0" ?>
<argos-configuration>
  <framework>
    <system threads="0" />
    <experiment length="$TIME_LIMIT" ticks_per_second="10" random_seed="$seed" />
  </framework>
  <controllers>
    <$tag library="build/lib/libex3_controllers" id="$robot">
      <actuators>
        <pipuck_differential_drive implementation="default" />
        <pipuck_leds implementation="color" medium="leds" />
      </actuators>
      <sensors>
        <pipuck_rangefinders implementation="default" range="0.3" />
        <pipuck_system implementation="default" />
      </sensors>
      <params />
    </$tag>
  </controllers>
  <loop_functions library="build/lib/libex3_loop_functions" label="ex3_loop_functions"
                  map="$map" beacon_order="$order" result="$OUT/$name.txt" />
  <arena size="3.6, 3.6, 1" center="0,0,0.5">
    <pipuck id="$robot" led_medium="leds">
      <body position="0,0,0" orientation="0,0,0" />
      <controller config="$robot" />
    </pipuck>
  </arena>
  <physics_engines><dynamics2d id="dyn2d" /></physics_engines>
  <media><led id="leds" /></media>
  $vis
</argos-configuration>
EOF
}

# one run without the window; the result goes to $OUT/NAME.txt
run_one() {
   local robot=$1 map=$2 order=$3 name=$4
   rm -f "$OUT/$name.txt"
   write_argos "$robot" "$map" "$order" "$name" 0
   argos3 -z -c "$OUT/$name.argos" > "$OUT/$name.log" 2>&1
   [ -s "$OUT/$name.txt" ] || echo "result=crashed (see $OUT/$name.log)" > "$OUT/$name.txt"
}

# field FILE KEY: the value of KEY=... in a result file
field() { grep -o "$2=[^ ]*" "$1" 2>/dev/null | head -1 | cut -d= -f2; }

need_build() {
   if [ ! -f build/lib/libex3_loop_functions.so ] || [ ! -f build/lib/libex3_controllers.so ]; then
      echo "Compile the workspace first: ./compile_ws.sh" >&2; exit 1
   fi
}

name_of() { echo "$(basename "$2" .map)__$1__$3"; }

case "${1:-all}" in
   run|watch)
      [ $# -ge 3 ] || { echo "usage: ./check.sh $1 ROBOT MAP [ORDER]" >&2; exit 2; }
      [ -f "$3" ] || { echo "no arena file '$3'" >&2; exit 2; }
      need_build
      order=${4:-random}
      name=$(name_of "$2" "$3" "$order")
      if [ "$1" = run ]; then
         run_one "$2" "$3" "$order" "$name"; cat "$OUT/$name.txt"
      else
         write_argos "$2" "$3" "$order" "${name}_gui" 1 && argos3 -c "$OUT/${name}_gui.argos"
      fi
      exit 0 ;;
   _run)   # internal: used by the parallel runs below
      run_one "$2" "$3" "$4" "$5"; exit 0 ;;
   all) ;;
   *) echo "usage: ./check.sh [run|watch ROBOT MAP [ORDER]]" >&2; exit 2 ;;
esac

need_build
mkdir -p "$OUT"
ORDERS="key_first goal_first"
JOBS=$(mktemp)
for map in arenas/*.map; do
   for r in bug1 bug2; do
      for o in $ORDERS; do echo "$r $map $o $(name_of $r "$map" $o)" >> "$JOBS"; done
   done
done
echo "Running $(wc -l < "$JOBS") simulations..."
xargs -P "$(nproc)" -L 1 "$0" _run < "$JOBS"
rm -f "$JOBS"

show() {   # show FILE: a short line for one run
   local f=$1
   case "$(field "$f" result)" in
      escaped) printf "escaped  %6ss  key %s" "$(field "$f" time)" "$(field "$f" key)" ;;
      failed)  printf "FAILED   (%s, key %s)" "$(field "$f" why)" "$(field "$f" key)" ;;
      *)       printf "%s" "$(cat "$f")" ;;
   esac
}

for r in bug1 bug2; do
   echo
   n=0; ok=0
   for map in arenas/*.map; do
      for o in $ORDERS; do
         f="$OUT/$(name_of $r "$map" $o).txt"
         n=$((n + 1)); [ "$(field "$f" result)" = escaped ] && ok=$((ok + 1))
         printf "  %-5s %-22s %-10s %s\n" "$r" "$(basename "$map")" "$o" "$(show "$f")"
      done
   done
   printf "  %-5s escaped %d of %d\n" "$r" "$ok" "$n"
done
