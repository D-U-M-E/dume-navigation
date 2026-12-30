if [[ "$STATE" == unconfigured* ]]; then
    timeout 20s ros2 lifecycle set "$NODE" configure
    STATE=$(timeout 10s ros2 lifecycle get "$NODE")
fi
if [[ "$STATE" == inactive* ]]; then
    timeout 20s ros2 lifecycle set "$NODE" activate
    STATE=$(timeout 10s ros2 lifecycle get "$NODE")
fi
if [[ "$STATE" != active* ]]; then
    echo "Costmap not active: $STATE" >&2
    exit 1
fi

# Select a full OccupancyGrid topic (not costmap_raw or costmap_updates).
TOPIC=${COSTMAP_TOPIC:-}
if [[ -z "$TOPIC" ]]; then
    for ((i=0; i<10; i++)); do
        mapfile -t TOPICS < <(ros2 topic list -t | awk '$1 ~ /costmap/ && $0 ~ /\[nav_msgs\/msg\/OccupancyGrid\]/ {print $1}')
        if [[ ${#TOPICS[@]} -eq 1 ]]; then
            TOPIC=${TOPICS[0]}
            break
        elif [[ ${#TOPICS[@]} -gt 1 ]]; then
            printf 'Multiple full costmaps found:\n%s\n' "${TOPICS[*]}" >&2
            echo 'Set COSTMAP_TOPIC=/your/obstacle_only_costmap when invoking this script.' >&2
            exit 1
        fi
        sleep 1
    done
fi
if [[ -z "$TOPIC" ]]; then
    echo 'No full costmap OccupancyGrid topic found.' >&2
    exit 1
fi

echo "Fusing /map + $TOPIC + /scan -> /corrected_map"
python3 "$HERE/map_fusion.py" --ros-args -p "costmap_topic:=$TOPIC" "$@"

