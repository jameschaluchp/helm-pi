#!/usr/bin/env bash
set -euo pipefail

# Direct V4L2 MJPG -> GStreamer x264enc -> MediaMTX RTSP publisher (no uStreamer hop).
NAME="${1:?front or rear}"
DEVICE="${DEVICE:?set DEVICE in /etc/helm/<name>.env}"
WIDTH="${WIDTH:-1280}"
HEIGHT="${HEIGHT:-720}"
FPS="${FPS:-25}"
BITRATE="${BITRATE:-2400}"
RTSP_URL="rtsp://127.0.0.1:8554/${NAME}"

exec /usr/bin/gst-launch-1.0 -e \
  v4l2src device="${DEVICE}" ! \
  "image/jpeg,width=${WIDTH},height=${HEIGHT},framerate=${FPS}/1" ! \
  jpegdec ! videoconvert ! "video/x-raw,format=I420" ! \
  x264enc tune=zerolatency speed-preset=ultrafast threads=2 bitrate="${BITRATE}" \
    vbv-buf-capacity=300 key-int-max="${FPS}" bframes=0 byte-stream=true \
    option-string="slice-max-size=950" ! \
  "video/x-h264,profile=constrained-baseline" ! \
  h264parse config-interval=1 ! \
  rtspclientsink location="${RTSP_URL}" protocols=tcp latency=0
