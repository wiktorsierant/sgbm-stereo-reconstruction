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
```

## Uruchomienie

### 1. Rekonstrukcja 3D i automatyczna ewaluacja (dane skalibrowane Middlebury)
Jeśli w folderze z obrazami wejściowymi znajduje się plik referencyjny `disp0.pfm`, program automatycznie obliczy metryki błędu (MAE, RMSE, Bad Pixel Rate) oraz wygeneruje kolorową mapę dysparycji (`.png`) i chmurę punktów (`.ply`):

```bash
./build/sgbm_stereo data/sample/im0.png data/sample/im1.png data/sample/calib.txt output/jadeplant.ply 0.25
```

### 2. Rekonstrukcja 3D z niekalibrowanych zdjęć ze smartfona (`--rectify`)
Flaga `--rectify` uruchamia rektyfikację epipolarną (SIFT + RANSAC) przed obliczeniem mapy dysparycji i zapisuje wyprostowane obrazy (`rectified_left.jpg`, `rectified_right.jpg`) w katalogu wyjściowym:

```bash
./build/sgbm_stereo data/phone/left.jpg data/phone/right.jpg --rectify output/phone_cloud.ply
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

## Wizualizacja wyników (CloudCompare)

### Zbiór skalibrowany Middlebury (*Jadeplant*)
| Mapa dysparycji (SGBM) | Chmura punktów 3D (CloudCompare) |
| :---: | :---: |
| ![Mapa dysparycji Jadeplant](docs/images/jadeplant_disp.png) | ![Chmura punktów Jadeplant](docs/images/jadeplant_cloud.png) |

### Para zdjęć wykonana smartfonem (po rektyfikacji SIFT + RANSAC)
![Chmura punktów ze smartfona](docs/images/phone_cloud.png)
