# Helm Pi

Raspberry Pi 5 dual-camera WebRTC streamer, GNSS telemetry API, and dead-man teleop service for Helm vehicles.

## Install (Raspberry Pi 5)

```sh
sudo ./scripts/install.sh
```

## Run

```sh
sudo systemctl enable --now helm-media helm-camera@front helm-camera@rear helm-server
```

## Test

```sh
pytest -q
```
