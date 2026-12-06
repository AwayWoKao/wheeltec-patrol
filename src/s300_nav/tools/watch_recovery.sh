#!/bin/bash
# watch_recovery.sh [logfile]
LOG=${1:-/tmp/nav/launch.log}
tail -f "$LOG" | grep --line-buffered -E 'stall window|stall guard tripped|escape #|escape backed|escape contact|escape skips|escape done|staging|Reached the goal|Failed to make progress|Goal (succeeded|failed)'
