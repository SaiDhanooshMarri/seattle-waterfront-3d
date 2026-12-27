#!/bin/sh
# Makes the whole film without supervision (needs hours of full graphics load, so only with the fan on):  sh tools/film.sh fan-on
# Can be stopped and started again at any time: finished frames are kept. After a change of the scene delete videos/frames first.
[ "$1" = fan-on ] || { echo "Turn the fan on first, then: sh tools/film.sh fan-on"; exit 1; }
cd "$(dirname "$0")/.." && mkdir -p logs videos || exit 1; S=logs/SUMMARY.txt; bad=0; last=x
while :; do
  if tasklist 2>/dev/null | grep -qi CarlaUE4; then sleep 120; continue; fi
  out=$(node tools/record.mjs frames 540 2>&1 | tail -n 3); echo "$(date +%H:%M) $out" >> logs/film.log
  left=$(echo "$out" | sed -n 's/.*left \([0-9]*\).*/\1/p'); echo "$out" | grep -q 'missing frames 0' && left=0
  [ "$left" = 0 ] && break
  if [ -z "$left" ] || [ "$left" = "$last" ]; then bad=$((bad + 1)); else bad=0; fi; last=$left
  [ $bad -ge 5 ] && { echo "FAILED: no new frames five times, $left left, see logs/film.log" > $S; exit 1; }
done
node tools/record.mjs join >> logs/film.log 2>&1 && ls -la videos/city_world_film.mp4 > $S && echo ALL_DONE >> $S || { echo "FAILED: joining, see logs/film.log" > $S; exit 1; }
