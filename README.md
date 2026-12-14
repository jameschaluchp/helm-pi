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

## Open API (TLS `:8891`, Bearer token)

- `GET /api/info` · `GET /api/status` · `GET /api/location` · `GET /api/motor/log`
- `WSS /api/teleop` · `POST /api/teleop/cmd` (set `HELM_CORS_ORIGIN` for web apps)
