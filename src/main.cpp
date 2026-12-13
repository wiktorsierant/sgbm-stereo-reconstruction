#include "DisparityEvaluator.hpp"
#include "StereoReconstructor.hpp"
#include "UncalibratedRectifier.hpp"

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

int main(int argc, char* argv[]) {
    bool useRectify = false;
    std::vector<std::string> args;

    for (int i = 1; i < argc; ++i) {
        const std::string arg{argv[i]};
        if (arg == "--rectify") {
            useRectify = true;
        } else {
            args.push_back(arg);
        }
    }

    const std::size_t minArgs = useRectify ? 3 : 4;
    if (args.size() < minArgs) {
        std::cerr << "Uzycie:\n"
                  << "  Tryb skalibrowany:    " << argv[0]
                  << " <left_image> <right_image> <calib_txt> <output_ply> [scale=0.25] [config_yaml=config/sgbm_params.yaml]\n"
                  << "  Tryb nieskalibrowany: " << argv[0]
                  << " <left_image> <right_image> --rectify <output_ply> [scale=1.0] [config_yaml=config/sgbm_params.yaml]\n";
        return EXIT_FAILURE;
    }

    try {
        const std::filesystem::path leftImagePath{args[0]};
        const std::filesystem::path rightImagePath{args[1]};

        std::filesystem::path calibFilePath;
        std::filesystem::path outputPlyPath;
        double imageScale = useRectify ? 1.0 : 0.25;
        std::filesystem::path configYamlPath = "config/sgbm_params.yaml";

        if (useRectify) {
            outputPlyPath = args[2];
            if (args.size() >= 4) {
                imageScale = std::stod(args[3]);
            }
            if (args.size() >= 5) {
                configYamlPath = args[4];
            }
        } else {
            calibFilePath = args[2];
            outputPlyPath = args[3];
            if (args.size() >= 5) {
                imageScale = std::stod(args[4]);
            }
            if (args.size() >= 6) {
                configYamlPath = args[5];
            }
        }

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

        const std::filesystem::path outputDir =
            outputPlyPath.has_parent_path() ? outputPlyPath.parent_path() : std::filesystem::path(".");
        std::filesystem::create_directories(outputDir);

        if (useRectify) {
            stereo::UncalibratedRectifier rectifier;
            auto [rectifiedLeft, rectifiedRight] = rectifier.rectifyStereoPair(leftColor, rightColor);
            leftColor = rectifiedLeft;
            rightColor = rectifiedRight;

            const auto rectLeftPath = outputDir / "rectified_left.jpg";
            const auto rectRightPath = outputDir / "rectified_right.jpg";
            cv::imwrite(rectLeftPath.string(), leftColor);
            cv::imwrite(rectRightPath.string(), rightColor);
            std::cout << "[OK] Zapisano wyprostowane obrazy do: " << rectLeftPath << " oraz " << rectRightPath << '\n';
        }

        cv::Mat leftGray;
        cv::Mat rightGray;
        cv::cvtColor(leftColor, leftGray, cv::COLOR_BGR2GRAY);
        cv::cvtColor(rightColor, rightGray, cv::COLOR_BGR2GRAY);

        stereo::StereoReconstructor reconstructor;
        stereo::CameraCalibration calibration;

        if (useRectify) {
            calibration.focalLengthPixels = 0.8 * static_cast<double>(leftColor.cols);
            calibration.principalPointX = static_cast<double>(leftColor.cols) / 2.0;
            calibration.principalPointY = static_cast<double>(leftColor.rows) / 2.0;
            calibration.disparityOffsetPixels = 0.0;
            calibration.baselineMeters = 0.08;
            calibration.recommendedNumDisparities = 128;
        } else {
            calibration = reconstructor.loadMiddleburyCalibration(calibFilePath, imageScale);
        }

        const auto sgbmParams = reconstructor.loadSgbmParameters(configYamlPath, calibration.recommendedNumDisparities);

        std::cout << "[INFO] Rozdzielczosc robocza: " << leftColor.cols << "x" << leftColor.rows
                  << " | f=" << calibration.focalLengthPixels << " px | B=" << calibration.baselineMeters
                  << " m | blockSize=" << sgbmParams.blockSize
                  << " | numDisparities=" << sgbmParams.numDisparities << '\n';

        const auto startTime = std::chrono::steady_clock::now();
        const cv::Mat disparityFloat = reconstructor.computeDisparityMap(leftGray, rightGray, sgbmParams);
        const auto endTime = std::chrono::steady_clock::now();

        const auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime).count();
        std::cout << "[OK] Obliczono mape dysparycji w " << elapsedMs << " ms.\n";

        // Ewaluacja dokladnosci wzgledem Ground Truth (data/sample/disp0.pfm)
        const std::filesystem::path gtPath = leftImagePath.parent_path() / "disp0.pfm";
        if (!useRectify && std::filesystem::exists(gtPath)) {
            stereo::DisparityEvaluator evaluator;
            const cv::Mat gtDisparity = evaluator.loadGroundTruthDisparity(gtPath, imageScale);
            const auto metrics = evaluator.evaluate(disparityFloat, gtDisparity);

            std::cout << std::fixed << std::setprecision(3)
                      << "[EVAL] Valid pixels: " << metrics.validPixelCount
                      << " | MAE: " << metrics.meanAbsoluteError << " px"
                      << " | RMSE: " << metrics.rootMeanSquaredError << " px"
                      << " | Bad (>1px): " << metrics.badPixelRate1PxPercent << "%"
                      << " | Bad (>2px): " << metrics.badPixelRate2PxPercent << "%\n";
        }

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