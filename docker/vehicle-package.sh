# Resolve only declared dependencies. The same manifest drives direct colcon builds.
vehicle_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
vehicle_package=$(python3 -B "$vehicle_root/scripts/vehicle_config.py" --package "$vehicle_root") || exit 2
