#!/usr/bin/env bash
set -euo pipefail

repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
run_user=${SUDO_USER:-$USER}
run_group=$(id -gn "$run_user")
direct_ip=${MR2_DIRECT_AP_IP:-$(hostname -I | awk '{print $1}')}
direct_ip=${direct_ip:-127.0.0.1}
ros_overlay=${MR2_ROS_OVERLAY:-}
node_override=${MR2_NODE_BIN:-}
configure_ap=false
dry_run=false
runtime_config=${MR2_DIRECT_CONFIG:-${XDG_CONFIG_HOME:-$HOME/.config}/mr2/rover-direct.env}
enable_services=false
start_services=false
manual_launch=true
skip_build=false

usage() {
  cat <<'EOF'
Usage: scripts/rover_direct_config.bash [--ros-overlay PATH] [--skip-build] [--manual|--enable|--start] [--dry-run]

Installs the native Jetson dashboard/nginx and systemd unit files.
  --skip-build  Reuse installed gateway dependencies and dashboard/dist
  --manual      Stop/disable the rover service for direct ros2 launch (default)
  --enable      Use systemd mode: enable rover-direct at boot without starting
  --start       Use systemd mode: enable and start/restart rover-direct

--ros-overlay PATH selects an existing Jazzy install/setup.bash outside the repo.
--node-bin PATH selects the pinned Node runtime.
--configure-ap additionally configures NetworkManager AP settings (MR2_AP_*).
--dry-run prints the selected paths/actions without installing or changing files.
The selected overlay and Node path are saved for rover_direct_run.bash.
Dashboard layout is preserved. Default configuration keeps the current network.
EOF
}

while (($# > 0)); do
  case "$1" in
    --ros-overlay) ros_overlay="${2:?--ros-overlay requires a path}"; shift ;;
    --node-bin) node_override="${2:?--node-bin requires a path}"; shift ;;
    --configure-ap) configure_ap=true ;;
    --dry-run) dry_run=true ;;
    --skip-build)
      skip_build=true
      ;;
    --manual)
      manual_launch=true
      enable_services=false
      start_services=false
      ;;
    --enable)
      manual_launch=false
      enable_services=true
      ;;
    --start)
      manual_launch=false
      enable_services=true
      start_services=true
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown argument: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
  shift
done

runtime_args=(--print-runtime)
if [[ -n $ros_overlay ]]; then runtime_args+=(--ros-overlay "$ros_overlay"); fi
if [[ -n $node_override ]]; then runtime_args+=(--node-bin "$node_override"); fi
runtime=$("$repo_root/scripts/rover_direct_run.bash" "${runtime_args[@]}")
node_bin=${runtime%%$'\n'*}
ros_overlay=${runtime#*$'\n'}
ros_setup=/opt/ros/jazzy/setup.bash
export PATH="$(dirname "$node_bin"):$PATH"
if [[ $dry_run == true ]]; then
  printf 'Node: %s\nROS overlay: %s\nRuntime paths: %s\nHTTPS address: %s\n' "$node_bin" "$ros_overlay" "$runtime_config" "$direct_ip"
  printf 'Dashboard layout: unchanged; build=%s, manual=%s, enable=%s, start=%s, configure_ap=%s\n' "$([[ $skip_build == true ]] && echo false || echo true)" "$manual_launch" "$enable_services" "$start_services" "$configure_ap"
  echo 'Plan: deploy dashboard, nginx HTTPS/proxy configuration and optional systemd startup.'
  exit 0
fi
if [[ $EUID -eq 0 ]]; then
  echo 'Run as the rover user; privileged installation commands use sudo internally.' >&2
  exit 1
fi
if [[ $configure_ap == true ]]; then
  interface=${MR2_AP_INTERFACE:?Set MR2_AP_INTERFACE for the optional AP configuration}
  password=${MR2_AP_PASSWORD:-}
  if [[ -z $password && -t 0 ]]; then
    read -r -s -p 'AP WPA2 password: ' password; echo
  fi
  if (( ${#password} < 8 || ${#password} > 63 )); then
    echo 'AP password must contain 8..63 characters.' >&2; exit 1
  fi
fi
missing_packages=()
for package in nginx openssl rsync socat; do
  if ! command -v "$package" >/dev/null 2>&1; then missing_packages+=("$package"); fi
done
if ((${#missing_packages[@]})); then
  sudo apt-get update
  sudo apt-get install -y --no-install-recommends "${missing_packages[@]}"
fi
required_commands=(node npm nginx openssl rsync sed socat)
if [[ $configure_ap == true ]]; then required_commands+=(nmcli); fi
for command_name in "${required_commands[@]}"; do
  if ! command -v "$command_name" >/dev/null 2>&1; then
    echo "Required dependency missing: $command_name. Install it before configuration." >&2
    exit 1
  fi
done

if [[ $skip_build == false ]]; then
  (
    cd "$repo_root/base/gateway"
    set +u
    # shellcheck disable=SC1091
    source "$ros_setup"
    # shellcheck disable=SC1090
    source "$ros_overlay"
    set -u
    npm ci
  )
  (
    cd "$repo_root/dashboard"
    npm ci --include=dev
    VITE_ROSBRIDGE_URL= \
      VITE_XBEE_WS_URL= \
      VITE_VIDEO_WS_URL= \
      VITE_VIDEO_STREAMS_URL= \
      npm run build
  )
elif [[ ! -d $repo_root/dashboard/dist ]]; then
  echo "--skip-build was used but dashboard/dist does not exist." >&2
  exit 1
fi

escape_replacement() {
  sed 's/[&|]/\\&/g' <<<"$1"
}

escaped_repo_root=$(escape_replacement "$repo_root")
escaped_user=$(escape_replacement "$run_user")
escaped_group=$(escape_replacement "$run_group")
escaped_node=$(escape_replacement "$node_bin")
escaped_runtime=$(escape_replacement "$runtime_config")

rendered_dir=$(mktemp -d)
cleanup() {
  rm -rf "$rendered_dir"
}
trap cleanup EXIT

sed "s|__MR2_DIRECT_AP_IP__|$(escape_replacement "$direct_ip")|g" \
  "$repo_root/scripts/nginx/mr2-rover-direct.conf.template" \
  >"$rendered_dir/mr2-rover-direct.conf"

for unit in mr2-rover-direct; do
  sed \
    -e "s|__REPO_ROOT__|$escaped_repo_root|g" \
    -e "s|__MR2_USER__|$escaped_user|g" \
    -e "s|__MR2_GROUP__|$escaped_group|g" \
    -e "s|__NODE_BIN__|$escaped_node|g" \
    -e "s|__RUNTIME_CONFIG__|$escaped_runtime|g" \
    "$repo_root/scripts/systemd/${unit}.service.template" \
    >"$rendered_dir/${unit}.service"
done

ssl_dir=/etc/nginx/ssl
ssl_key="$ssl_dir/mr2-rover-direct.key"
ssl_cert="$ssl_dir/mr2-rover-direct.crt"
certificate_ips=(127.0.0.1 "$direct_ip")
for address in $(hostname -I); do
  if [[ $address =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ && " ${certificate_ips[*]} " != *" $address "* ]]; then
    certificate_ips+=("$address")
  fi
done
certificate_sans=()
for certificate_ip in "${certificate_ips[@]}"; do
  certificate_sans+=("IP:$certificate_ip")
done
certificate_sans+=(DNS:rover DNS:rover.local)
certificate_san_csv=$(IFS=,; echo "${certificate_sans[*]}")

sudo install -d -m 0755 /var/www/mr2-dashboard
sudo rsync -a --delete "$repo_root/dashboard/dist/" /var/www/mr2-dashboard/
sudo install -d -m 0755 /etc/nginx/snippets "$ssl_dir"
sudo install -m 0644 \
  "$repo_root/scripts/nginx/mr2-rover-direct-locations.conf" \
  /etc/nginx/snippets/mr2-rover-direct-locations.conf
sudo install -m 0644 \
  "$rendered_dir/mr2-rover-direct.conf" \
  /etc/nginx/sites-available/mr2-rover-direct
sudo ln -sfn \
  /etc/nginx/sites-available/mr2-rover-direct \
  /etc/nginx/sites-enabled/mr2-rover-direct

certificate_needs_refresh=false
if [[ ! -f $ssl_key || ! -f $ssl_cert ]]; then
  certificate_needs_refresh=true
else
  current_sans=$(openssl x509 -in "$ssl_cert" -noout -ext subjectAltName 2>/dev/null || true)
  for certificate_ip in "${certificate_ips[@]}"; do
    if [[ $current_sans != *"IP Address:$certificate_ip"* ]]; then
      certificate_needs_refresh=true
      break
    fi
  done
fi

if [[ $certificate_needs_refresh == true ]]; then
  echo "Generating rover-direct TLS certificate for: ${certificate_ips[*]}"
  generated_key="$rendered_dir/mr2-rover-direct.key"
  generated_cert="$rendered_dir/mr2-rover-direct.crt"
  (
    umask 077
    openssl req -x509 -nodes -days 365 \
      -newkey rsa:2048 \
      -keyout "$generated_key" \
      -out "$generated_cert" \
      -subj "/CN=$direct_ip" \
      -addext "subjectAltName=$certificate_san_csv"
  )
  sudo install -m 0600 "$generated_key" "$ssl_key"
  sudo install -m 0644 "$generated_cert" "$ssl_cert"
fi

mkdir -p "$(dirname "$runtime_config")"
if [[ -f $runtime_config ]]; then cp -p "$runtime_config" "$runtime_config.bak"; fi
(umask 077; printf 'MR2_ROS_OVERLAY=%q\nMR2_NODE_BIN=%q\n' "$ros_overlay" "$node_bin" >"$runtime_config")

for unit in mr2-rover-direct; do
  sudo install -m 0644 \
    "$rendered_dir/${unit}.service" \
    "/etc/systemd/system/${unit}.service"
done

sudo nginx -t
sudo systemctl daemon-reload
sudo systemctl enable --now nginx
sudo systemctl reload nginx

# Older rover-direct installs used separate PTY and gateway services. Keep them
# disabled so they cannot race the processes now owned by rover_direct.launch.py.
legacy_services=(mr2-xbee-sim.service mr2-gateway-direct.service)
sudo systemctl disable --now "${legacy_services[@]}" 2>/dev/null || true

services=(mr2-rover-direct.service)
if [[ $manual_launch == true ]]; then
  sudo systemctl disable --now "${services[@]}" 2>/dev/null || true
elif [[ $enable_services == true ]]; then
  sudo systemctl enable "${services[@]}"
fi
if [[ $start_services == true ]]; then
  sudo systemctl restart "${services[@]}"
fi

echo "Installed rover-direct files for https://${direct_ip}"
echo "TLS certificate IP SANs: ${certificate_ips[*]}"
if [[ $configure_ap == true ]]; then
  connection=${MR2_AP_CONNECTION:-MR2-Rover-AP}
  ssid=${MR2_AP_SSID:-MR2-Rover}
  if ! nmcli -t -f NAME connection show | grep -Fxq "$connection"; then
    sudo nmcli connection add type wifi ifname "$interface" con-name "$connection" ssid "$ssid"
  fi
  sudo nmcli connection modify "$connection" connection.interface-name "$interface" \
    connection.autoconnect yes 802-11-wireless.mode ap 802-11-wireless.band "${MR2_AP_BAND:-bg}" \
    802-11-wireless.ssid "$ssid" 802-11-wireless-security.key-mgmt wpa-psk \
    802-11-wireless-security.psk "$password" ipv4.method shared \
    ipv4.addresses "${MR2_DIRECT_AP_CIDR:-$direct_ip/24}" ipv6.method disabled
  sudo nmcli connection up "$connection"
fi
if [[ $manual_launch == true ]]; then
  echo "Manual launch mode is ready; mr2-rover-direct.service is stopped and disabled."
  echo "Start with: $repo_root/scripts/rover_direct_run.bash"
elif [[ $start_services == false ]]; then
  echo "The rover-direct service was enabled but not started."
fi
