#!/bin/bash
# Run inside the official Simulator build container, with /out as a temporary mount.
set -euo pipefail
src_dir="$(dirname "$0")"
world_dir=/home/ros/go1_ws/install/go1_simulation/share/go1_simulation/worlds
g++ -O2 -Wall -Wextra -fPIC -shared "$src_dir/contact_observer.cpp" \
  -o /out/libt5_contact_observer.so $(pkg-config --cflags --libs gazebo)
for world in course_w10 course_w20; do
  sed '/<\/world>/i\    <plugin name="local_t5_contact_observer" filename="/t5-observer/libt5_contact_observer.so"/>' \
    "$world_dir/$world.world" > "/out/$world.world"
done
