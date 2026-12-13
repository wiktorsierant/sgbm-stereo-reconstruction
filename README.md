# Stereo 3D Reconstruction using Semi-Global Block Matching (SGBM)

Projekt zaliczeniowy w C++23 i OpenCV generujący kolorowe chmury punktów 3D (`.ply`) na podstawie par zdjęć stereoskopowych — zarówno dla skalibrowanych zbiorów laboratoryjnych (Middlebury), jak i niekalibrowanych par zdjęć wykonanych smartfonem.

## Struktura projektu

- `include/StereoReconstructor.hpp`, `src/StereoReconstructor.cpp` – wczytywanie kalibracji Middlebury, obliczanie mapy dysparycji algorytmem SGBM oraz eksport chmury punktów 3D do formatu PLY.
- `include/DisparityEvaluator.hpp`, `src/DisparityEvaluator.cpp` – ewaluacja dokładności mapy dysparycji względem danych referencyjnych (`disp0.pfm`) przy użyciu metryk MAE, RMSE oraz Bad Pixel Rate.
- `include/UncalibratedRectifier.hpp`, `src/UncalibratedRectifier.cpp` – rektyfikacja niekalibrowanych par obrazów ze smartfona (detekcja cech SIFT, dopasowanie, estymacja macierzy fundamentalnej RANSAC i transformacja perspektywiczna).
- `config/sgbm_params.yaml` – konfiguracja parametrów algorytmu SGBM.
- `data/sample/` – scena referencyjna Middlebury (*Jadeplant*: `im0.png`, `im1.png`, `calib.txt`, `disp0.pfm`).
- `data/phone/` – przykładowa para zdjęć wykonana smartfonem (`left.jpg`, `right.jpg`).

## Budowanie projektu (macOS / Linux)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build