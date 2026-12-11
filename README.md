# Stereo 3D Reconstruction using Semi-Global Block Matching (SGBM)

Projekt zaliczeniowy generujący chmury punktów 3D na podstawie par zdjęć stereoskopowych przy użyciu algorytmu SGBM (OpenCV).

## Budowanie projektu (macOS / Linux)
```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build

./build/sgbm_stereo
