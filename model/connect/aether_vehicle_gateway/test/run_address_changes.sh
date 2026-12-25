#!/usr/bin/env bash
set -euo pipefail

if (( $# != 4 || EUID != 0 )); then
    echo "Usage: sudo bash $0 CORE_IMAGE CORE_CHECKOUT GATEWAY_BINARY EVIDENCE_DIR" >&2
    exit 2
fi
image=$1
checkout=$(realpath "$2")
gateway=$(realpath "$3")
evidence=$(realpath -m "$4")
source_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
[[ -x "$gateway" && -r "$checkout/install/robot_core/setup.bash" ]]
mkdir -p "$evidence"
work=$(mktemp -d /tmp/aether-gateway-fixture.XXXXXXXX)
name=${work##*/}
bus_address="unix:path=$work/bus.sock"
avahi_pid=
cleanup() {
    if [[ -n "$avahi_pid" ]]; then
        kill -TERM "$avahi_pid" 2>/dev/null || true
        wait "$avahi_pid" || true
    fi
    docker rm -f "$name" >/dev/null 2>&1 || true
    for log in gateway.log test.log avahi.log publisher.log browse.log; do
        if [[ -f "$work/$log" ]]; then cp -- "$work/$log" "$evidence/"; fi
    done
    rm -rf -- "$work"
}
trap cleanup EXIT
chmod 0755 "$work"
mkdir "$work/sysnet" "$work/avahi"
for name_in_fixture in edge0 edge1; do
    mkdir -p "$work/sysnet/$name_in_fixture/device"
    echo 1 > "$work/sysnet/$name_in_fixture/type"
done
# A fixture marker models the sysfs shape of a physical NIC, solely inside this container.
chown 1000:1000 "$work"
mounts=(
    --mount "type=bind,source=$checkout,target=/workspace/aether,readonly"
    --mount "type=bind,source=$gateway,target=/gateway,readonly"
    --mount "type=bind,source=$source_dir/test,target=/gateway-test,readonly"
    --mount "type=bind,source=$work,target=/fixture"
    --mount "type=bind,source=$work/sysnet,target=/sys/class/net,readonly"
)
docker run -d --name "$name" --network none --pull never --user 1000:1000 \
    -e ROS_DOMAIN_ID=218 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    "${mounts[@]}" --entrypoint /bin/sleep "$image" infinity >/dev/null
pid=$(docker inspect --format '{{.State.Pid}}' "$name")
[[ "$pid" -gt 1 && "$(readlink "/proc/$pid/ns/net")" != "$(readlink /proc/self/ns/net)" ]]
net() { nsenter -t "$pid" -n -- "$@"; }
for n in 0 1 2; do
    net ip link add "edge$n" type veth peer name "peer$n"
    net ip link set "peer$n" up
done
net ip link set edge2 up
net ip addr add 198.18.3.20/24 dev edge2

cat > "$work/avahi.conf" <<'CONF'
[server]
host-name=aether-address-fixture
use-ipv4=yes
use-ipv6=no
[publish]
publish-addresses=no
publish-hinfo=no
publish-workstation=no
CONF
net unshare --mount --propagation private bash -c '
    set -e
    work=$1
    export DBUS_SYSTEM_BUS_ADDRESS=$2
    script=$3
    mount --bind "$work/avahi" /run/avahi-daemon
    dbus-daemon --system --address="$DBUS_SYSTEM_BUS_ADDRESS" --nofork --nopidfile &
    bus=$!
    avahi= publisher=
    trap '\''for child in "$publisher" "$avahi" "$bus"; do
        if [[ -n "$child" ]]; then kill "$child" 2>/dev/null || true; fi
    done'\'' EXIT
    for _ in {1..40}; do [[ ! -S "$work/bus.sock" ]] || break; sleep .1; done
    avahi-daemon --no-drop-root --no-chroot --file="$work/avahi.conf" &
    avahi=$!
    /usr/bin/python3 "$script" "$work/identity" 18497 aether-address-fixture AddressFixture \
        >"$work/publisher.log" 2>&1 &
    publisher=$!
    trap '\''exit'\'' TERM INT
    wait "$avahi"
' isolated "$work" "$bus_address" "$source_dir/scripts/publish_bound_addresses.py" >"$work/avahi.log" 2>&1 &
avahi_pid=$!

docker exec "$name" bash -c '
    source /opt/ros/jazzy/setup.bash
    source /workspace/aether/install/robot_core/setup.bash
    exec python3 -u /gateway-test/address_changes.py /gateway /fixture
' >"$work/test.log" 2>&1 &
validation=$!

await_request() {
    local step=$1
    for _ in {1..150}; do
        [[ ! -e "$work/$step.request" ]] || return 0
        kill -0 "$validation" 2>/dev/null || break
        sleep .1
    done
    cat "$work/test.log" "$work/gateway.log" "$work/avahi.log" "$work/publisher.log" >&2
    return 1
}

browse() {
    local expected=$1 observed raw
    for _ in {1..5}; do
        raw=$(DBUS_SYSTEM_BUS_ADDRESS="$bus_address" timeout 4 avahi-browse \
            --parsable --resolve --terminate _aether-robot._tcp 2>/dev/null) ||
            [[ "$?" == 124 ]] || return 1
        observed=$(awk -F ';' '/^=/ && /id=aether-address-fixture/ {print $8}' <<<"$raw" | sort -u | paste -sd, -)
        if [[ "$observed" == "$expected" ]]; then
            echo "PASS DNS-SD resolved: ${observed:-none}" | tee -a "$work/browse.log"
            return
        fi
    done
    echo "Expected DNS-SD '$expected'; got '$observed'" >&2
    return 1
}

await_request dual
for n in 0 1; do net ip link set "edge$n" up; done
net ip addr add 198.18.1.20/24 dev edge0
net ip addr add 198.18.2.20/24 dev edge1
touch "$work/dual.done"
await_request browse_dual
browse '198.18.1.20,198.18.2.20'
touch "$work/browse_dual.done"
await_request renumber
net ip addr del 198.18.1.20/24 dev edge0
net ip addr add 198.18.1.21/24 dev edge0
touch "$work/renumber.done"
await_request browse_renumber
browse '198.18.1.21,198.18.2.20'
touch "$work/browse_renumber.done"
await_request offline
for n in 0 1; do net ip link set "edge$n" down; done
touch "$work/offline.done"
await_request browse_offline
browse ''
touch "$work/browse_offline.done"
await_request dual_again
for n in 0 1; do net ip link set "edge$n" up; done
touch "$work/dual_again.done"
await_request browse_fixed
browse '198.18.3.20'
touch "$work/browse_fixed.done"
wait "$validation"
cat "$work/test.log"
