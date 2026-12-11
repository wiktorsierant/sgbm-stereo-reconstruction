#include <cstdlib>
#include <iostream>
#include <opencv2/opencv.hpp>

int main(int argc, char* argv[]) {
    std::cout << "OpenCV version: " << CV_VERSION << '\n';
    std::cout << "Liczba argumentow: " << argc << '\n';
    return EXIT_SUCCESS;
}
