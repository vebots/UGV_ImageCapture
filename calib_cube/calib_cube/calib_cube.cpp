//ArUcoマーカを用いたキャリブレーション

#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <iostream>

int main() {
    cv::VideoCapture cap(0);  // 内蔵カメラ使用
    if (!cap.isOpened()) {
        std::cerr << "Failed to open camera." << std::endl;
        return -1;
    }

    // カメラ内部パラメータ（例として仮の値を使用）
    cv::Mat cameraMatrix = (cv::Mat1d(3, 3) <<
        1000, 0, 320,
        0, 1000, 240,
        0, 0, 1);
    cv::Mat distCoeffs = cv::Mat::zeros(1, 5, CV_64F);

    // ArUco辞書と検出器
    auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);

    while (true) {
        cv::Mat frame;
        cap >> frame;

        std::vector<int> ids;
        std::vector<std::vector<cv::Point2f>> corners;
        cv::aruco::detectMarkers(frame, dictionary, corners, ids);

        if (!ids.empty()) {
            // マーカーの姿勢を推定
            std::vector<cv::Vec3d> rvecs, tvecs;
            double markerLength = 0.05;  // マーカー1辺の長さ（メートル）
            cv::aruco::estimatePoseSingleMarkers(corners, markerLength, cameraMatrix, distCoeffs, rvecs, tvecs);

            // 描画と表示
            for (size_t i = 0; i < ids.size(); ++i) {
                cv::aruco::drawAxis(frame, cameraMatrix, distCoeffs, rvecs[i], tvecs[i], 0.03);
                std::cout << "ID: " << ids[i] << ", rvec: " << rvecs[i] << ", tvec: " << tvecs[i] << std::endl;
            }
        }

        cv::imshow("ArUco Cube Pose", frame);
        if (cv::waitKey(1) == 27) break;  // ESCキーで終了
    }

    return 0;
}
