#!/usr/bin/env sh
# Build the WebAssembly + WebGL2 universal viewer (robin.js + robin.wasm).
set -eu

SCRIPT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
ROOT_DIR="$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)"

EXPORTS='["_malloc","_free","_robin_web_init","_robin_web_tex_count","_robin_web_tex_file","_robin_web_tex_is_srgb","_robin_web_upload_tex","_robin_web_upload_tex_img","_robin_web_set_context_lost","_robin_web_resize","_robin_web_set_tier","_robin_web_get_tier","_robin_web_max_dpr","_robin_web_gpu_info","_robin_web_orbit","_robin_web_pan","_robin_web_zoom","_robin_web_key","_robin_web_preset","_robin_web_mood","_robin_web_gesture_count","_robin_web_gesture_name","_robin_web_select_gesture","_robin_web_play_gesture","_robin_web_status","_robin_web_fps"]'

echo "Building Robin Live WebAssembly + WebGL2 bundle..."
emcc -std=c11 -O3 \
  -I"$ROOT_DIR/core" -I"$ROOT_DIR/renderer" \
  "$ROOT_DIR"/core/*.c "$ROOT_DIR"/renderer/draw_gl.c "$SCRIPT_DIR/main_web.c" -lm \
  -s USE_WEBGL2=1 -s FULL_ES3=1 -s ALLOW_MEMORY_GROWTH=1 \
  -s INITIAL_MEMORY=100663296 -s MAXIMUM_MEMORY=536870912 \
  -s EXPORTED_FUNCTIONS="$EXPORTS" \
  -s EXPORTED_RUNTIME_METHODS='["ccall","cwrap","UTF8ToString","HEAPU8"]' \
  -s MODULARIZE=1 -s EXPORT_NAME="createRobinModule" \
  -o "$SCRIPT_DIR/robin.js"

echo "Done: $SCRIPT_DIR/robin.js and $SCRIPT_DIR/robin.wasm"
