# Source from the mounted checkout. Never construct a path from unchecked input.
case "${ZKXS_VEHICLE_TYPE-track}" in
    track) vehicle_package=track_launch ;;
    *) echo 'Unsupported ZKXS_VEHICLE_TYPE (expected track)' >&2; exit 2 ;;
esac
