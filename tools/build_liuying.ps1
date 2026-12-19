$ErrorActionPreference = 'Stop'
Push-Location "$PSScriptRoot/.."
$oldPath = $env:Path
try {
    $lib = "$HOME/.conda/envs/model_cpp/Library"
    $env:Path = "$lib/mingw-w64/bin;$lib/bin;$oldPath"
    $sdl = 'build/_deps/sdl2-build'
    & "$lib/mingw-w64/bin/cc.exe" -O2 -std=c11 -Icore -Irenderer "-I$sdl/include/SDL2" "-I$sdl/include-config-release/SDL2" "-I$sdl/include" tools/liuying_static.c core/body.c core/geom.c renderer/draw_gl.c -o build/liuying_static.exe "-L$sdl" "-Wl,--undefined=WinMain" -lSDL2main -lSDL2 -lopengl32 -luser32 -lgdi32 -lm -lkernel32 -lwinmm -limm32 -lole32 -loleaut32 -lversion -luuid -ladvapi32 -lsetupapi -ldinput8 -lshell32 -static-libgcc
    if ($LASTEXITCODE) { throw "Build failed" }
} finally {
    $env:Path=$oldPath
    Pop-Location
}

