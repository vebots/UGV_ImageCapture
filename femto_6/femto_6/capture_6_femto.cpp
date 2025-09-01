// GNSS_Trigger_Femto6.cpp

#include <chrono>
#include <fstream>
#include <iostream>
#include <thread>
#include <vector>
#include <filesystem>
#include <ctime>
#include <string>
#include <memory>
#include <mutex>

#include <conio.h>
#include <libobsensor/ObSensor.hpp>
#include "serial_read.h"


constexpr int DEVICE_COUNT = 6;
const std::string BASE_DIR = "C:/Users/user/Desktop/Femto_Captures";

struct DeviceContext {
    std::shared_ptr<ob::Device> device;
    std::shared_ptr<ob::Pipeline> pipeline;
    std::string serial_number;
};

std::string current_timestamp_str() {
    auto now = std::chrono::system_clock::now();
    auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count();
    std::time_t t = now_ms / 1000;
    std::tm tm;
    localtime_s(&tm, &t);
    char buf[64];
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
    return std::string(buf) + "_" + std::to_string(now_ms % 1000);
}

void save_images(const std::vector<std::shared_ptr<ob::FrameSet>>& frameSets,
    const std::vector<DeviceContext>& devices,
    const std::string& session_dir,
    const std::string& utc_str) {
    for (size_t i = 0; i < frameSets.size(); ++i) {
        auto& frames = frameSets[i];
        if (!frames) continue;

        auto color = frames->colorFrame();
        auto depth = frames->depthFrame();
        std::string dev_sn = devices[i].serial_number;
        std::string dev_dir = session_dir + "/" + dev_sn;
        std::filesystem::create_directories(dev_dir);

        if (color) {
            std::string color_path = dev_dir + "/" + utc_str + "_color.jpg";
            std::ofstream(color_path, std::ios::binary)
                .write(reinterpret_cast<const char*>(color->data()), color->dataSize());
        }
        if (depth) {
            std::string depth_path = dev_dir + "/" + utc_str + "_depth.bin";
            std::ofstream(depth_path, std::ios::binary)
                .write(reinterpret_cast<const char*>(depth->data()), depth->dataSize());
        }
    }
}

int main() {
    // ========== GNSS初期化 ==========
    char port[] = "COM3";
    int baud = 115200;
    int sensorType = SERIAL_READ_DLL_GNSS;
    if (serialInit(port, baud, sensorType) < 1) {
        std::cerr << "GNSS初期化失敗\n";
        return 1;
    }
    std::cout << "GNSS初期化成功\n";

    // ========== Orbbec初期化 ==========
    ob::Context ctx;
    ctx.setLoggerSeverity(OB_LOG_SEVERITY_WARN);
    auto devList = ctx.queryDeviceList();

    if (devList->deviceCount() < DEVICE_COUNT) {
        std::cerr << "接続カメラ数不足: " << devList->deviceCount() << "台\n";
        return 1;
    }

    std::vector<DeviceContext> devices;
    for (int i = 0; i < DEVICE_COUNT; ++i) {
        DeviceContext dctx;
        dctx.device = devList->getDevice(i);
        dctx.serial_number = dctx.device->getDeviceInfo()->serialNumber();
        dctx.pipeline = std::make_shared<ob::Pipeline>(dctx.device);

        auto cfg = std::make_shared<ob::Config>();
        cfg->enableStream(dctx.pipeline->getStreamProfileList(OB_SENSOR_COLOR)->getProfile(OB_PROFILE_DEFAULT));
        cfg->enableStream(dctx.pipeline->getStreamProfileList(OB_SENSOR_DEPTH)->getProfile(OB_PROFILE_DEFAULT));
        dctx.pipeline->start(cfg);

        devices.push_back(dctx);
        std::cout << "カメラ[" << i << "] Serial: " << dctx.serial_number << "\n";
    }

    // ========== 保存先ディレクトリ ==========
    std::string session_dir = BASE_DIR + "/" + current_timestamp_str();
    std::filesystem::create_directories(session_dir);

    std::cout << "[Enter]で開始, [q]で終了\n";
    while (!_kbhit() || _getch() != '\r') {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    std::cout << "撮影開始\n";
    std::string last_gga_time;

    bool running = true;
    while (running) {
        if (_kbhit() && _getch() == 'q') break;

        GGAData gga = serialGetGgaData();
        const int CAPTURE_INTERVAL_MS = 200;  // 撮影周期（例：200ms）
        auto last_capture_time = std::chrono::steady_clock::now();

        while (running) {
            if (_kbhit() && _getch() == 'q') break;

            auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_capture_time).count() >= CAPTURE_INTERVAL_MS) {
                last_capture_time = now;

                // フレーム取得・保存処理の呼び出し
                std::vector<std::shared_ptr<ob::FrameSet>> frameSets(DEVICE_COUNT);
                std::vector<std::thread> threads;
                for (int i = 0; i < DEVICE_COUNT; ++i) {
                    threads.emplace_back([&frameSets, &devices, i]() {
                        frameSets[i] = devices[i].pipeline->waitForFrames(100);
                        });
                }
                for (auto& t : threads) t.join();

                // 時間文字列は現在時刻を生成
                std::string utc_str = current_timestamp_str();
                save_images(frameSets, devices, session_dir, utc_str);
                std::cout << "[SAVED] Time: " << utc_str << std::endl;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }


    for (auto& d : devices) d.pipeline->stop();
    std::cout << "終了しました\n";
    return 0;
}
