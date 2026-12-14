#!/usr/bin/env bash
set -euo pipefail

SRC_DIR="$(cd "$(dirname "$0")/.." && pwd)"
sudo install -d -o james -g james -m 755 /opt/helm /etc/helm
sudo cp -r "${SRC_DIR}/helm_pi" "${SRC_DIR}/scripts" "${SRC_DIR}/tests" /opt/helm/
sudo chmod +x /opt/helm/scripts/publish-camera.sh
sudo chown -R james:james /opt/helm

# Generate private viewer token once
if [ ! -f /etc/helm/viewer-token ]; then
  umask 077
  python3 -c 'import secrets; print(secrets.token_urlsafe(32))' | sudo tee /etc/helm/viewer-token >/dev/null
  sudo chown james:james /etc/helm/viewer-token
  sudo chmod 600 /etc/helm/viewer-token
fi

# Generate self-signed TLS cert once (includes raspberrypi.local and current private IPs)
if [ ! -f /etc/helm/server.crt ] || [ ! -f /etc/helm/server.key ]; then
  SAN="DNS:raspberrypi.local,DNS:localhost,IP:127.0.0.1"
  for ip in $(hostname -I); do
    case "$ip" in
      *:*) ;;
      *) SAN="${SAN},IP:${ip}" ;;
    esac
  done
  sudo openssl req -x509 -newkey rsa:2048 -nodes -days 825 \
    -keyout /etc/helm/server.key -out /etc/helm/server.crt \
    -subj "/CN=raspberrypi.local" \
    -addext "subjectAltName=${SAN}"
  sudo chown james:james /etc/helm/server.key /etc/helm/server.crt
  sudo chmod 600 /etc/helm/server.key
  sudo chmod 644 /etc/helm/server.crt
fi

# Render MediaMTX config using local private token
TOKEN=$(sudo cat /etc/helm/viewer-token)
sed "s|REPLACE_WITH_VIEWER_TOKEN|${TOKEN}|g" "${SRC_DIR}/config/mediamtx.yml.example" | sudo tee /etc/helm/mediamtx.yml >/dev/null
sudo chown james:james /etc/helm/mediamtx.yml
sudo chmod 600 /etc/helm/mediamtx.yml

# Seed camera env files if not present
for cam in front rear; do
  if [ ! -f "/etc/helm/${cam}.env" ]; then
    sudo cp "${SRC_DIR}/config/${cam}.env.example" "/etc/helm/${cam}.env"
    sudo chown james:james "/etc/helm/${cam}.env"
  fi
done

# Install systemd units
sudo cp "${SRC_DIR}/systemd/"*.service /etc/systemd/system/
sudo systemctl daemon-reload
echo "HELM_PI_INSTALLED"
