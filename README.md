# Stereo 3D Reconstruction using Semi-Global Block Matching (SGBM)

Projekt zaliczeniowy generujący chmury punktów 3D na podstawie par zdjęć stereoskopowych przy użyciu algorytmu SGBM (OpenCV).

## Budowanie projektu (macOS / Linux)
```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build

./build/sgbm_stereo
```

## Ewaluacja parametrów SGBM

Porównanie wyników dla różnych wartości `blockSize` oraz `numDisparities` na zbiorze Middlebury (`disp0.pfm`, skala `0.25`, rozdzielczość `658x497`):

| `blockSize` | `numDisparities` | Czas [ms] | Poprawne piksele | MAE [px] | RMSE [px] | Bad (>1 px) | Bad (>2 px) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 3 | 64 | 63 | 163 250 | 30.255 | 44.914 | 66.616% | 64.771% |
| 3 | 128 | 132 | 186 340 | 7.446 | 20.403 | 26.274% | 22.060% |
| 5 | 128 | 126 | 186 445 | 8.159 | 21.510 | 28.409% | 24.199% |
| 5 | 160 | 115 | 183 296 | 6.213 | 17.980 | 23.508% | 18.868% |
| 9 | 256 | 163 | 150 042 | 9.484 | 27.782 | 27.073% | 22.660% |

### Wnioski
- Zbyt mały zakres `numDisparities` (64) ucina obiekty blisko kamery i daje duży błąd (`MAE = 30.255 px`).
- Zwiększenie `blockSize` do 9 rozmywa krawędzie i wydłuża czas obliczeń do 163 ms.
- Najlepszy kompromis między błędem a czasem daje konfiguracja `blockSize = 5` i `numDisparities = 160`.
