#include "StereoReconstructor.hpp"

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <string>

int main(int argc, char* argv[]) {
    if (argc < 5) {
        std::cerr << "Uzycie: " << argv[0]
                  << " <left_image> <right_image> <calib_txt> <output_ply> [scale=0.25] [config_yaml=config/sgbm_params.yaml]\n";
        return EXIT_FAILURE;
    }

    try {
        const std::filesystem::path leftImagePath{argv[1]};
        const std::filesystem::path rightImagePath{argv[2]};
        const std::filesystem::path calibFilePath{argv[3]};
        const std::filesystem::path outputPlyPath{argv[4]};
        const double imageScale = (argc >= 6) ? std::stod(argv[5]) : 0.25;
        const std::filesystem::path configYamlPath = (argc >= 7) ? argv[6] : "config/sgbm_params.yaml";

        cv::Mat leftColor = cv::imread(leftImagePath.string(), cv::IMREAD_COLOR);
        cv::Mat rightColor = cv::imread(rightImagePath.string(), cv::IMREAD_COLOR);
        if (leftColor.empty() || rightColor.empty()) {
            std::cerr << "[BLAD] Nie udalo sie wczytac obrazow wejsciowych.\n";
            return EXIT_FAILURE;
        }

        if (imageScale != 1.0) {
            cv::resize(leftColor, leftColor, cv::Size(), imageScale, imageScale, cv::INTER_AREA);
            cv::resize(rightColor, rightColor, cv::Size(), imageScale, imageScale, cv::INTER_AREA);
        }

        cv::Mat leftGray;
        cv::Mat rightGray;
        cv::cvtColor(leftColor, leftGray, cv::COLOR_BGR2GRAY);
        cv::cvtColor(rightColor, rightGray, cv::COLOR_BGR2GRAY);

        stereo::StereoReconstructor reconstructor;
        const auto calibration = reconstructor.loadMiddleburyCalibration(calibFilePath, imageScale);
        const auto sgbmParams = reconstructor.loadSgbmParameters(configYamlPath, calibration.recommendedNumDisparities);

        std::cout << "[INFO] Rozdzielczosc robocza: " << leftColor.cols << "x" << leftColor.rows
                  << " | f=" << calibration.focalLengthPixels << " px | B=" << calibration.baselineMeters
                  << " m | numDisparities=" << sgbmParams.numDisparities << '\n';

        const auto startTime = std::chrono::steady_clock::now();
        const cv::Mat disparityFloat = reconstructor.computeDisparityMap(leftGray, rightGray, sgbmParams);
        const auto endTime = std::chrono::steady_clock::now();

        const auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime).count();
        std::cout << "[OK] Obliczono mape dysparycji w " << elapsedMs << " ms.\n";

        std::filesystem::path disparityPngPath = outputPlyPath;
        disparityPngPath.replace_extension(".png");
        reconstructor.saveColorDisparityImage(disparityFloat, disparityPngPath);
        std::cout << "[OK] Zapisano wizualizacje dysparycji do: " << disparityPngPath << '\n';

        reconstructor.exportPointCloudToPly(disparityFloat, leftColor, calibration, outputPlyPath, 10.0);

    } catch (const std::exception& ex) {
        std::cerr << "[WYJATEK] " << ex.what() << '\n';
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
