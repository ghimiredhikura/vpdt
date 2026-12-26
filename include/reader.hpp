#pragma once
#include <opencv2/core.hpp>
#include <filesystem>
#include <windows.h>
namespace junction {
namespace fs=std::filesystem;
fs::path executableDir();
constexpr int W=960,H=540;
struct Reader {
    HANDLE stream=nullptr,process=nullptr;
    explicit Reader(const fs::path& file,double start=0, bool archive=false, bool half=true);
    Reader(const Reader&)=delete;
    Reader& operator=(const Reader&)=delete;
    ~Reader();
    bool next(cv::Mat&);
};
void saveImage(const fs::path&, const cv::Mat&);
}
