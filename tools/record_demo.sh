#!/usr/bin/env bash
# Records the whole screen (X11) to an mp4. Stop with Ctrl+C.
OUT="${1:-demo.mp4}"
RES="$(xdpyinfo 2>/dev/null | awk '/dimensions:/ {print $2}')"
RES="${RES:-1920x1080}"
echo "Recording ${RES} to ${OUT}  (Ctrl+C to stop)"
ffmpeg -y -video_size "${RES}" -framerate 30 -f x11grab -i "${DISPLAY:-:0.0}" \
       -c:v libx264 -preset ultrafast -crf 23 -pix_fmt yuv420p "${OUT}"
