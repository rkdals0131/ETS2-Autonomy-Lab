g++ -O2 -std=c++20 -static -mwindows "$PSScriptRoot/figure.cpp" -o "$PSScriptRoot/figure.exe" -lgdiplus -lgdi32
if ($LASTEXITCODE) { throw "Viewer build failed" }
