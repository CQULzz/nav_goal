# Source after ROS 2 Humble. Optional extracted Gazebo Classic + AEDE overlay.
if [ -n "${AEDE_CACHE:-}" ]; then
  ros="$AEDE_CACHE/runtime/opt/ros/humble"
  usr="$AEDE_CACHE/runtime/usr"
  multi="$usr/lib/x86_64-linux-gnu"
  export PATH="$ros/bin:$usr/bin:/usr/bin:$PATH"
  export AMENT_PREFIX_PATH="$ros:${AMENT_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$ros/lib:$multi:$usr/lib:$multi/gazebo-11/plugins:${LD_LIBRARY_PATH:-}"
  export PYTHONPATH="$ros/lib/python3.10/site-packages:$ros/local/lib/python3.10/dist-packages:${PYTHONPATH:-}"
  export GAZEBO_RESOURCE_PATH="$usr/share/gazebo-11"
  export GAZEBO_PLUGIN_PATH="$ros/lib:$multi/gazebo-11/plugins"
  export SDF_PATH="$usr/share/sdformat9"
  export OGRE_RESOURCE_PATH="$multi/OGRE-1.9.0"
  export AEDE_BIN="$AEDE_CACHE/build_ws/install/vehicle_simulator/lib/vehicle_simulator/vehicleSimulator"
else
  export AEDE_BIN="${AEDE_BIN:-$(ros2 pkg prefix vehicle_simulator)/lib/vehicle_simulator/vehicleSimulator}"
fi
export GAZEBO_MODEL_DATABASE_URI=''
export GAZEBO_IP=127.0.0.1
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export MPLBACKEND=Agg
