#!/usr/bin/env bash
set -euo pipefail

SRC_DIR="$(cd "$(dirname "$0")/.." && pwd)"
RUN_USER="${HELM_USER:-${SUDO_USER:-$USER}}"
sudo install -d -o "${RUN_USER}" -g "${RUN_USER}" -m 755 /opt/helm /etc/helm
sudo cp -r "${SRC_DIR}/helm_pi" "${SRC_DIR}/scripts" "${SRC_DIR}/tests" /opt/helm/
sudo chmod +x /opt/helm/scripts/publish-camera.sh
sudo chown -R "${RUN_USER}:${RUN_USER}" /opt/helm

# Generate private viewer token once
if [ ! -f /etc/helm/viewer-token ]; then
  umask 077
  python3 -c 'import secrets; print(secrets.token_urlsafe(32))' | sudo tee /etc/helm/viewer-token >/dev/null
  sudo chown "${RUN_USER}:${RUN_USER}" /etc/helm/viewer-token
  sudo chmod 600 /etc/helm/viewer-token
fi

# Generate self-signed TLS cert once (includes hostname.local and current private IPs)
if [ ! -f /etc/helm/server.crt ] || [ ! -f /etc/helm/server.key ]; then
  HOST_LOCAL="$(hostname).local"
  SAN="DNS:${HOST_LOCAL},DNS:localhost,IP:127.0.0.1"
  for ip in $(hostname -I); do
    case "$ip" in
      *:*) ;;
      *) SAN="${SAN},IP:${ip}" ;;
    esac
  done
  sudo openssl req -x509 -newkey rsa:2048 -nodes -days 825 \
    -keyout /etc/helm/server.key -out /etc/helm/server.crt \
    -subj "/CN=${HOST_LOCAL}" \
    -addext "subjectAltName=${SAN}"
  sudo chown "${RUN_USER}:${RUN_USER}" /etc/helm/server.key /etc/helm/server.crt
  sudo chmod 600 /etc/helm/server.key
  sudo chmod 644 /etc/helm/server.crt
fi

# Render MediaMTX config using local private token
TOKEN=$(sudo cat /etc/helm/viewer-token)
sed "s|REPLACE_WITH_VIEWER_TOKEN|${TOKEN}|g" "${SRC_DIR}/config/mediamtx.yml.example" | sudo tee /etc/helm/mediamtx.yml >/dev/null
sudo chown "${RUN_USER}:${RUN_USER}" /etc/helm/mediamtx.yml
sudo chmod 600 /etc/helm/mediamtx.yml

# Seed camera env files if not present
for cam in front rear; do
  if [ ! -f "/etc/helm/${cam}.env" ]; then
    sudo cp "${SRC_DIR}/config/${cam}.env.example" "/etc/helm/${cam}.env"
    sudo chown "${RUN_USER}:${RUN_USER}" "/etc/helm/${cam}.env"
  fi
done

# Install systemd units rendered for the active service user
for unit in "${SRC_DIR}/systemd/"*.service; do
  sed "s|REPLACE_WITH_USER|${RUN_USER}|g" "${unit}" | sudo tee "/etc/systemd/system/$(basename "${unit}")" >/dev/null
done
sudo systemctl daemon-reload
echo "HELM_PI_INSTALLED"
