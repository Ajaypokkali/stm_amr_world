#!/usr/bin/env bash
# Usage: ./toggle_barricade.sh [add|remove] [central|west|south]
ACTION="${1:-add}"
LOC="${2:-central}"
NAME="barricade_${LOC}"

case "$LOC" in
  central) X=15.0; Y=10.5; YAW=0.0 ;;
  west)    X=1.0;  Y=10.5; YAW=0.0 ;;
  south)   X=11.0; Y=0.0;  YAW=1.5708 ;;
  *) echo "Unknown location: $LOC (use: central, west, or south)"; exit 1 ;;
esac

WORLD=$(gz topic -l | grep -m1 '/world/.*/clock' | sed -E 's|/world/([^/]+)/clock|\1|')
WORLD="${WORLD:-corridor_crowd}"

if [ "$ACTION" = "remove" ]; then
  gz service -s "/world/${WORLD}/remove" \
    --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"${NAME}\", type: MODEL"
  echo "Removed ${NAME}"
else
  SDF="<sdf version='1.8'><model name='${NAME}'><static>true</static><pose>${X} ${Y} 0.5 0 0 ${YAW}</pose><link name='link'><collision name='c'><geometry><box><size>2.6 0.25 1.0</size></box></geometry></collision><visual name='v'><geometry><box><size>2.6 0.25 1.0</size></box></geometry><material><ambient>1 0.05 0.05 1</ambient><diffuse>1 0.05 0.05 1</diffuse><emissive>1 0.05 0.05 1</emissive></material></visual></link></model></sdf>"
  gz service -s "/world/${WORLD}/create" \
    --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 3000 \
    --req "sdf: \"${SDF}\""
  echo "Spawned bright-red barricade '${NAME}' at (${X}, ${Y})"
fi
