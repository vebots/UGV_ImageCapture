#define _CRT_SECURE_NO_WARNINGS

#include <libobsensor/ObSensor.hpp>
#include <opencv2/opencv.hpp>
#include <filesystem>
#include <iostream>
#include <fstream>
#include <vector>
#include <memory>

namespace fs = std::filesystem;

const cv::Size CHESSBOARD_SIZE(9, 6);
const float SQUARE_SIZE_MM = 23.0f;
const int MIN_SAMPLES = 20;

// CSV保存
void saveIntrinsicsCSV(const std::string& sn, const cv::Mat& K, const cv::Mat& D, double reproj_err,
    const std::string& csv_file = "intrinsics_all.csv") {
    std::ofstream ofs;
    bool exists = fs::exists(csv_file);
    ofs.open(csv_file, std::ios::app);
    if (!exists) {
        ofs << "SN,fx,fy,cx,cy,k1,k2,p1,p2,k3,reprojection_error\n";
    }

    ofs << sn << ","
        << K.at<double>(0, 0) << "," << K.at<double>(1, 1) << ","
        << K.at<double>(0, 2) << "," << K.at<double>(1, 2) << ",";
    for (int i = 0; i < D.total(); i++) {
        ofs << D.at<double>(i);
        if (i < D.total() - 1) ofs << ",";
    }
    ofs << "," << reproj_err << "\n";
    ofs.close();
}

// カメラ内部キャリブレーション
void calibrateCameraFromImages(const std::string& sn, const std::string& folder) {
    std::vector<std::vector<cv::Point3f>> objpoints;
    std::vector<std::vector<cv::Point2f>> imgpoints;
    cv::Size imageSize;

    std::vector<cv::Point3f> objp;
    for (int i = 0; i < CHESSBOARD_SIZE.height; i++)
        for (int j = 0; j < CHESSBOARD_SIZE.width; j++)
            objp.push_back(cv::Point3f(j * SQUARE_SIZE_MM, i * SQUARE_SIZE_MM, 0));

    for (auto& entry : fs::directory_iterator(folder)) {
        cv::Mat img = cv::imread(entry.path().string());
        if (img.empty()) continue;
        imageSize = img.size();

        cv::Mat gray;
        cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
        std::vector<cv::Point2f> corners;
        bool found = cv::findChessboardCorners(gray, CHESSBOARD_SIZE, corners);
        if (found) {
            cv::cornerSubPix(gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
                cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.001));
            imgpoints.push_back(corners);
            objpoints.push_back(objp);
        }
    }

    if (imgpoints.size() < 10) {
        std::cout << sn << ": 有効画像が少なすぎます" << std::endl;
        return;
    }

    cv::Mat K, D;
    std::vector<cv::Mat> rvecs, tvecs;
    double reproj_err = cv::calibrateCamera(objpoints, imgpoints, imageSize, K, D, rvecs, tvecs);

    saveIntrinsicsCSV(sn, K, D, reproj_err);
    std::cout << sn << " calibration done, reprojection error: " << reproj_err << std::endl;
}

// 1台ずつフレーム取得→保存→キャリブレーション
void captureAndCalibrateDevice(std::shared_ptr<ob::Device> dev, const std::string& sn) {
    std::string folder = "./calib_images/" + sn;
    fs::create_directories(folder);

    // デバイスを指定してPipelineを作成
    ob::Pipeline pipe(dev);

    // Configを作成しストリームを有効化
    auto cfg = std::make_shared<ob::Config>();
    cfg->enableVideoStream(OB_STREAM_COLOR); // カラーのみ

    // setDeviceは存在しないので削除
    // cfg->setDevice(sn.c_str()); ← この行を削除

    pipe.start(cfg);

    std::cout << "Device " << sn << " streaming. Move chessboard." << std::endl;
    std::cout << "Press 's' to save frame, 'c' to calibrate, 'q' to skip." << std::endl;

    int saved = 0;
    cv::namedWindow("Live", cv::WINDOW_AUTOSIZE);

    while (saved < MIN_SAMPLES) {
        auto frameset = pipe.waitForFrameset();
        if (!frameset) continue;

        // フレームをColorFrame型にキャスト
        auto colorFrame = std::dynamic_pointer_cast<ob::VideoFrame>(frameset->getFrame(OB_FRAME_COLOR));
        if (!colorFrame) continue;  // キャスト失敗は無視

        int h = colorFrame->getHeight();
        int w = colorFrame->getWidth();

        cv::Mat img(h, w, CV_8UC3, (void*)colorFrame->data());
        cv::cvtColor(img, img, cv::COLOR_RGB2BGR);
        cv::putText(img, "SN: " + sn, cv::Point(50, 50), cv::FONT_HERSHEY_SIMPLEX, 1.0,
            cv::Scalar(0, 255, 0), 2);

        cv::imshow("Live", img);
        char key = cv::waitKey(30);
        if (key == 's') {
            std::string fname = folder + "/frame_" + std::to_string(saved) + ".png";
            cv::imwrite(fname, img);
            saved++;
            std::cout << "Saved " << fname << std::endl;
        }
        else if (key == 'c') {
            break;
        }
        else if (key == 'q') {
            saved = MIN_SAMPLES;
            break;
        }
    }

    pipe.stop();
    cv::destroyAllWindows();

    calibrateCameraFromImages(sn, folder);
}

int main() try {
    ob::Context ctx;
    auto list = ctx.queryDeviceList();

    int count = list->deviceCount();

    for (int i = 0; i < count; i++) {
        auto dev = list->getDevice(i);
        auto info = dev->getDeviceInfo();
        std::string sn = info->sn;
        // アンダースコアあり、ポインタなので -> 演算子使用

        captureAndCalibrateDevice(dev, sn);  // 例：キャリブレーション関数呼び出し
    }

    std::cout << "All cameras done. CSV saved as intrinsics_all.csv" << std::endl;
    return 0;
}
catch (ob::Error& e) {
    std::cerr << "function:" << e.getFunction() << "\nargs:" << e.getArgs()
        << "\nmessage:" << e.what() << "\ntype:" << e.getExceptionType() << std::endl;
    return -1;
}
