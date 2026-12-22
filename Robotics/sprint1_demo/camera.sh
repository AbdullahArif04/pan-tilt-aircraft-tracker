#!/usr/bin/env bash
# Moves the Gazebo camera while the demo is running.
#   bash camera.sh aircraft   chase camera behind the aircraft
#   bash camera.sh head       back to the pan-tilt head
#   bash camera.sh sky        high view of the whole scene
source /opt/ros/jazzy/setup.bash
case "${1:-head}" in
  aircraft)
    gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 2000 --req 'data: "aircraft"'
    gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 2000 --req 'x: -600, y: 0, z: 150' ;;
  head)
    gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 2000 --req 'data: ""'
    gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean --timeout 2000 \
      --req 'pose: {position: {x: -10, y: -8, z: 4}, orientation: {x: 0, y: 0.04, z: 0.31, w: 0.95}}' ;;
  sky)
    gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 2000 --req 'data: ""'
    gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean --timeout 2000 \
      --req 'pose: {position: {x: -9000, y: -9000, z: 5000}, orientation: {x: 0, y: 0.12, z: 0.38, w: 0.92}}' ;;
  *) echo "usage: camera.sh aircraft|head|sky"; exit 1 ;;
esac
