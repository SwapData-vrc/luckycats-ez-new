#!/bin/sh
hdr="$1"
out="$2"

body=$(
  grep -oE '\bvoid[[:space:]]+[A-Za-z_][A-Za-z0-9_]*[[:space:]]*\([[:space:]]*\)[[:space:]]*;' "$hdr" |
    sed -E 's/.*void[[:space:]]+([A-Za-z0-9_]+).*/\1/' |
    grep -vx 'default_constants' |
    while read -r id; do
      label=$(echo "$id" | sed -e 's/_/ /g' -e 's/\b\(.\)/\u\1/g')
      echo "  screen::add_routine(\"$label\", $id);"
    done
)

new=$(
  echo '#include "autons.hpp"'
  echo '#include "screen.hpp"'
  echo ''
  echo 'void screen_register_autons() {'
  [ -n "$body" ] && echo "$body"
  echo '}'
  echo ''
  echo 'namespace {'
  echo 'const bool auton_table_registered = (screen_register_autons(), true);'
  echo '}'
)

old=$(cat "$out" 2>/dev/null)
[ "$new" = "$old" ] || printf '%s\n' "$new" > "$out"
