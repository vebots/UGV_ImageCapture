// Developed by Satake & Yamasaki June, 2025

#include <fstream>
#include <chrono>
#include <thread>
#include <iostream>
#include <string>
#include <filesystem>
#include <ctime>
#include <conio.h>
#include <vector>

#include "ObSensor.hpp"

//#include "serial_read.h"

enum class CaptureMode {
    PERIODIC,
    MANUAL
};

struct CaptureConfig {
    CaptureMode mode = CaptureMode::PERIODIC;
    int interval_ms = 50; // 20 fps
    int duration_sec = 1800; // 30 min.
    int device_count = 3;   //デバイス数
};

CaptureConfig parse_arguments(int argc, char** argv) {
    CaptureConfig config;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--mode" && i + 1 < argc) {
            config.mode = (argv[++i] == "manual") ? CaptureMode::MANUAL : CaptureMode::PERIODIC;
        }
        else if (arg == "--interval" && i + 1 < argc) {
            config.interval_ms = std::stoi(argv[++i]);
        }
        else if (arg == "--duration" && i + 1 < argc) {
            config.duration_sec = std::stoi(argv[++i]);
        }
        else if (arg == "--devices" && i + 1 < argc) {
            config.device_count = std::stoi(argv[++i]);
        }
    }
    return config;
}

struct DeviceContext {
    std::shared_ptr<ob::Device> device;
    std::shared_ptr<ob::Pipeline> pipeline;
    std::string serial_number;
};

void save_images(const std::vector<std::shared_ptr<ob::FrameSet>>& frameSets,
    const std::chrono::steady_clock::time_point& now,
    const std::string& output_dir,
    const std::vector<DeviceContext>& devices)
{
    auto now_sys = std::chrono::system_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now_sys.time_since_epoch()).count();
    std::time_t now_time_t = std::chrono::system_clock::to_time_t(now_sys);
    std::tm tm;
    localtime_s(&tm, &now_time_t);

    char timestamp[64];
    std::strftime(timestamp, sizeof(timestamp), "%Y%m%d_%H%M%S", &tm);
    int ms_part = ms % 1000;

    for (size_t i = 0; i < frameSets.size(); ++i) {
        if (!frameSets[i]) continue;

        auto colorFrame = frameSets[i]->colorFrame();
        auto depthFrame = frameSets[i]->depthFrame();
        auto irFrame = frameSets[i]->irFrame();
        std::string device_name = devices[i].serial_number;
        std::string device_dir = output_dir + "/" + device_name;

        std::string time_str = std::string(timestamp) + std::to_string(ms_part);

        if (colorFrame) {
            std::string color_path = device_dir + "/" + time_str + "_color.jpg";
            std::ofstream(color_path, std::ios::binary)
                .write(reinterpret_cast<const char*>(colorFrame->data()), colorFrame->dataSize());
        }

        if (depthFrame) {
            std::string depth_path = device_dir + "/" + time_str + "_depth.bin";
            std::ofstream(depth_path, std::ios::binary)
                .write(reinterpret_cast<const char*>(depthFrame->data()), depthFrame->dataSize());
        }

        if (irFrame) {
            std::string ir_path = device_dir + "/" + time_str + "_ir.jpg";
            std::ofstream(ir_path, std::ios::binary)
                .write(reinterpret_cast<const char*>(irFrame->data()), irFrame->dataSize());
        }
    }
}

void check_input(bool& running, bool& capturing, bool& session_start) {
    if (_kbhit()) {
        int ch = _getch();
        if (ch == 'q') {
            running = false;
        }
        else if (ch == ' ') {
            capturing = false;
            std::cout << "\n撮影停止" << std::endl;
        }
        else if ((ch == '\r' || ch == '\n') && !capturing) {
            session_start = true;
        }
    }
}

int main(int argc, char** argv) {

    // Additional GNSS
    char port[16] = "COM3";
    int baud_rate = 115200;
    //int sensorType = SERIAL_READ_DLL_GNSS;
    //GGAData gga = { 0 };

    //int serial_ok = serialInit(port, baud_rate, sensorType); // Start GNSS read
    //if (serial_ok < 1) {
    //    std::cout << "Cannot init serial" << std::endl;
    //}
    //else {
    //    std::cout << "Init serial" << std::endl;
    //}


    const std::string BASE_OUTPUT_DIR = "C:/Users/user/Desktop/Femto_Captures";
    std::string current_session_dir;

    CaptureConfig config = parse_arguments(argc, argv);

    std::cout << "デバイス数: " << config.device_count << std::endl;
    std::cout << "撮影モード: " << (config.mode == CaptureMode::PERIODIC ? "周期" : "手動") << std::endl;
    std::cout << "撮影周期: " << config.interval_ms << " ms" << std::endl;
    std::cout << "撮影時間: " << config.duration_sec << " 秒" << std::endl;
    std::cout << "保存先: " << BASE_OUTPUT_DIR << std::endl;
    std::cout << "操作: Enterで開始, Spaceで停止, qで終了\n";

    std::filesystem::create_directories(BASE_OUTPUT_DIR);

    ob::Context ctx;
    ctx.setLoggerSeverity(OB_LOG_SEVERITY_WARN);

    try {
        auto devList = ctx.queryDeviceList();
        if (devList->deviceCount() < config.device_count) {
            throw std::runtime_error("接続デバイスが不足しています: "
                + std::to_string(devList->deviceCount()) + "/" + std::to_string(config.device_count));
        }

        std::vector<DeviceContext> devices;
        for (int i = 0; i < config.device_count; ++i) {
            DeviceContext ctx;
            ctx.device = devList->getDevice(i);
            ctx.serial_number = ctx.device->getDeviceInfo()->serialNumber();
            ctx.pipeline = std::make_shared<ob::Pipeline>(ctx.device);

            auto config_stream = std::make_shared<ob::Config>();
            config_stream->enableStream(
                ctx.pipeline->getStreamProfileList(OB_SENSOR_COLOR)->getProfile(OB_PROFILE_DEFAULT)
            );
            config_stream->enableStream(
                ctx.pipeline->getStreamProfileList(OB_SENSOR_DEPTH)->getProfile(OB_PROFILE_DEFAULT)
            );
            config_stream->enableStream(
                ctx.pipeline->getStreamProfileList(OB_SENSOR_IR)->getProfile(OB_PROFILE_DEFAULT)
            );


            ctx.pipeline->start(config_stream);
            devices.push_back(ctx);

            std::cout << "デバイス" << i << " シリアル番号: " << ctx.serial_number << std::endl;
        }

        bool running = true;
        bool capturing = false;
        bool session_start = false;

        while (running) {

            // GNSS
            //gga = serialGetGgaData();
            //std::cout << gga.header << "," << gga.latitude << "," << gga.longitude << std::endl;

            check_input(running, capturing, session_start);

            if (session_start) {
                std::time_t t = std::time(nullptr);
                std::tm tm;
                localtime_s(&tm, &t);
                char buf[100];
                std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
                current_session_dir = BASE_OUTPUT_DIR + "/" + buf;
                std::filesystem::create_directories(current_session_dir);

                for (const auto& dev : devices) {
                    std::string dev_dir = current_session_dir + "/" + dev.serial_number;
                    std::filesystem::create_directories(dev_dir);
                }

                std::cout << "撮影開始: " << current_session_dir << std::endl;

                capturing = true;
                session_start = false;

                auto start_time = std::chrono::steady_clock::now();
                auto last_save = start_time;

                while (capturing && running) {
                    check_input(running, capturing, session_start);

                    std::vector<std::shared_ptr<ob::FrameSet>> frameSets;
                    bool all_frames_valid = true;

                    for (size_t i = 0; i < devices.size(); ++i) {
                        if (i > 0) {
                            std::this_thread::sleep_for(std::chrono::milliseconds(5));
                        }

                        auto frameSet = devices[i].pipeline->waitForFrames(100);
                        if (!frameSet) {
                            all_frames_valid = false;
                            break;
                        }
                        frameSets.push_back(frameSet);
                    }

                    auto now = std::chrono::steady_clock::now();

                    if (all_frames_valid) {
                        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_save).count();
                        if (elapsed >= config.interval_ms) {
                            save_images(frameSets, now, current_session_dir, devices);
                            last_save = now;
                        }
                    }

                    auto total_elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - start_time).count();
                    if (config.mode == CaptureMode::PERIODIC && total_elapsed >= config.duration_sec) {
                        std::cout << "指定時間に達しました\n";
                        capturing = false;
                    }

                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }

                std::cout << "セッション終了\n";
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        for (auto& dev : devices) {
            dev.pipeline->stop();
        }
    }
    catch (const ob::Error& e) {
        std::cerr << "Error: " << e.getMessage() << std::endl;
        return 1;
    }
    catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}
