#!/usr/bin/env sh
set -eu
cd "$(dirname "$0")/.."
test -s core/baked_player.h && test -s core/static_pose.h || exit 1
# KEEPALIVE exports the Web entry points. live_app.c includes both player headers.
mkdir -p build
out=$(mktemp -d build/pages.XXXXXX)
if command -v python3 >/dev/null 2>&1; then py=python3; else py=python; fi
"$py" tools/liuying_web.py --stage "$out"
emcc -std=c11 -O3 -Icore -Irenderer core/*.c renderer/draw_gl.c web/main_web.c -lm \
  --no-entry -sMIN_WEBGL_VERSION=2 -sMAX_WEBGL_VERSION=2 -sFULL_ES3=1 \
  -sALLOW_MEMORY_GROWTH=1 -sINITIAL_MEMORY=100663296 -sMAXIMUM_MEMORY=536870912 \
  -sEXPORTED_FUNCTIONS=_malloc,_free -sEXPORTED_RUNTIME_METHODS=cwrap,UTF8ToString,HEAPU8 \
  -sMODULARIZE=1 -sEXPORT_NAME=createLiuyingModule -sENVIRONMENT=web \
  -o "$out/liuying.js"
test -s "$out/liuying.wasm"
# Keep previous output until the new build has succeeded.
if [ -e build/pages ]; then mv build/pages "$out.old"; fi
mv "$out" build/pages
echo 'Liuying WebGL2 site: build/pages'
