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
#include <sstream>
#include <iomanip>
#include <opencv2/opencv.hpp>

// for waiting CAN recv
#include <mutex>
#include <condition_variable>
#include <atomic>


#include <windows.h> // getExeDir

#include "ObSensor.hpp"
#include "ObSensor.h" 

#include "serial_read.h"
#include "lawicel_can.h"



// Global var
std::mutex _mtx;
std::condition_variable _cv;
std::atomic<uint64_t> _trigger_count = 0;   // CAN受信トリガー
int _camera_done_count = 0;     // ★ カメラが何台処理を終えたか
std::atomic<bool> _running(true);
static std::string _gnsstime; // [0.01s]
static bool _finish = false;
static double _recv_tod_s = 0.0;  // 0xC1受信時のPC時刻 (ローカル秒 of day), _mtx保護
static int _last_drained = 0;     // 受信時にFIFOから読み切った件数(滞留量), _mtx保護
static _u32 _can_ts_ms = 0;       // アダプタ付与タイムスタンプ[ms] (約60秒で周回), _mtx保護


struct DeviceContext_trad {
    std::shared_ptr<ob::Device> device;
    std::shared_ptr<ob::Pipeline> pipeline;
    std::string serial_number;

};

struct DeviceContext {
    std::shared_ptr<ob::Device> device;
    std::shared_ptr<ob::Pipeline> pipeline;
    std::string serial_number;

    std::mutex frameMtx;
    std::shared_ptr<ob::FrameSet> latestFrame;
};

//save
struct SaveTask {
    std::shared_ptr<ob::FrameSet> frame;
    std::string current_session_dir;
    std::shared_ptr<DeviceContext> device;
    std::string gnsstime;
    double recv_tod_s = 0.0;     // 0xC1受信時のPC時刻 (秒 of day)
    _u32 can_ts_ms = 0;          // アダプタ付与タイムスタンプ[ms]
    uint64_t trigger_count = 0;  // このタスクのトリガー番号
    int drained = 0;             // 受信時のFIFO滞留件数
    size_t queue_size = 0;       // 投入時の保存キュー長
};
std::queue<SaveTask> g_save_queue;
std::mutex g_save_mtx;
std::condition_variable g_save_cv;

// epoch[ms] → ローカル時刻の秒 of day (比較用)
static double epochMsToTodSeconds(uint64_t epoch_ms) {
    if (epoch_ms == 0) return 0.0;
    std::time_t tt = static_cast<std::time_t>(epoch_ms / 1000);
    std::tm tm;
    localtime_s(&tm, &tt);
    return tm.tm_hour * 3600 + tm.tm_min * 60 + tm.tm_sec + (epoch_ms % 1000) / 1000.0;
}


void save_images(const std::vector<std::shared_ptr<ob::FrameSet>>& frameSets,
    const std::chrono::steady_clock::time_point& now,
    const std::string& output_dir,
    const std::vector<DeviceContext_trad>& devices,
    std::ofstream& ofs,
    const GGAData& gga,
    const double& time,
    const double& lat, 
    const double& lon,
    const vnymr& ymr)
{
    auto now_sys = std::chrono::system_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now_sys.time_since_epoch()).count();
    std::time_t now_time_t = std::chrono::system_clock::to_time_t(now_sys);
    std::tm tm;
    localtime_s(&tm, &now_time_t);

    char timestamp[64];
    std::strftime(timestamp, sizeof(timestamp), "%Y%m%d_%H%M%S", &tm);
    int ms_part = ms % 1000;
    std::string time_str = std::string(timestamp) + std::to_string(ms_part);

    for (size_t i = 0; i < frameSets.size(); ++i) {
        if (!frameSets[i]) continue;

        auto colorFrame = frameSets[i]->colorFrame();
        auto depthFrame = frameSets[i]->depthFrame();
        auto irFrame = frameSets[i]->irFrame();
        std::string device_name = devices[i].serial_number;
        std::string device_dir = output_dir + "/" + device_name;

        if (colorFrame) {
            std::string color_path = device_dir + "/" + time_str + "_color.jpg";
            //cv::Mat frame(height, width, CV_8UC3, (void*)colorFrame->data());
            //cv::imwrite(color_path, frame);
            std::ofstream(color_path, std::ios::binary)
                .write(reinterpret_cast<const char*>(colorFrame->data()), colorFrame->dataSize());
        }

        if (depthFrame) {
            std::string depth_path = device_dir + "/" + time_str + "_depth.y16";
            std::ofstream(depth_path, std::ios::binary)
                .write(reinterpret_cast<const char*>(depthFrame->data()), depthFrame->dataSize());
        }

        if (irFrame) {
            std::string ir_path = device_dir + "/" + time_str + "_ir.y16";
            std::ofstream(ir_path, std::ios::binary)
                .write(reinterpret_cast<const char*>(irFrame->data()), irFrame->dataSize());
        }
    }

    ofs << time_str << ","
        << std::fixed << std::setprecision(2) << time << ","
        << std::fixed << std::setprecision(8) << lat << ","
        << std::fixed << std::setprecision(8) << lon << ","
        << std::fixed << std::setprecision(3) << gga.antenna_height << ","
        << std::fixed << std::setprecision(0) << gga.status << ","
        << std::fixed << std::setprecision(2) << ymr.yaw << "," << ymr.pitch << "," << ymr.roll << std::endl;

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

std::string getExeDir() {
    char fullPath[MAX_PATH];
    GetModuleFileNameA(NULL, fullPath, MAX_PATH);
    std::string path(fullPath);
    // 最後の'\\'（または'/'）以降を削除してディレクトリのみ取得
    size_t pos = path.find_last_of("\\/");
    return (pos == std::string::npos) ? "" : path.substr(0, pos);
}

bool traditionalCapture(int gnssCom, int imuCom, bool gnssConnect, bool imuConnect, int device_count) {

    // Additional GNSS
    char gnss_port[16];
    char imu_port[16];

    // int型のCOM番号から"COMxx"形式の文字列を生成
    std::string gnssStr = "COM" + std::to_string(gnssCom);
    std::string imuStr = "COM" + std::to_string(imuCom);

    // std::stringからchar配列に変換
    strcpy(gnss_port, gnssStr.c_str());
    strcpy(imu_port, imuStr.c_str());

    int baud_rate = 115200;

    if (gnssConnect) {
        int gnss_ok = serialInit(gnss_port, baud_rate, SERIAL_READ_DLL_GNSS); // Start GNSS read
        if (gnss_ok < 1) {
            std::cout << "Cannot init gnss" << std::endl;
        }
        else {
            std::cout << "Init gnss" << std::endl;
        }
    }
    GGAData gga = { 0 };

    if (imuConnect) {
        int imu_ok = serialInit(imu_port, baud_rate, SERIAL_READ_DLL_IMU); // Start IMU read
        if (imu_ok < 1) {
            std::cout << "Cannot init imu" << std::endl;
        }
        else {
            std::cout << "Init imu" << std::endl;
        }
    }
    vnymr ymr = { 0 };

    //const std::string BASE_OUTPUT_DIR = "D:/Dropbox/Public/Program/Femto/x64/Debug/Femto_Captures";
    const std::string BASE_OUTPUT_DIR = getExeDir();
    std::string current_session_dir;


    int interval_ms = 50;

    uint32_t width = 3840, height = 2160, fps = 30;

    std::cout << "デバイス数: " << device_count << std::endl;
    std::cout << "撮影モード: " << width << " x " << height << " " << fps << " fps" << std::endl;
    std::cout << "保存周期 > " << interval_ms << " ms" << std::endl;
    std::cout << "保存先: " << BASE_OUTPUT_DIR << std::endl;
    std::cout << "操作: Enterで開始, Spaceで停止, qで終了\n";

    std::filesystem::create_directories(BASE_OUTPUT_DIR);

    ob::Context ctx;
    ctx.setLoggerSeverity(OB_LOG_SEVERITY_WARN);

    /*uint32_t desired_width = 3840;
    uint32_t desired_height = 2160;
    uint32_t desired_fps = 30;*/

    std::ofstream cam_param;

    try {
        auto devList = ctx.queryDeviceList();
        if (devList->deviceCount() < device_count) {
            throw std::runtime_error("接続デバイスが不足しています: "
                + std::to_string(devList->deviceCount()) + "/" + std::to_string(device_count));
        }

        std::vector<DeviceContext_trad> devices;
        for (int i = 0; i < device_count; ++i) {
            DeviceContext_trad ctx;
            ctx.device = devList->getDevice(i);
            ctx.serial_number = ctx.device->getDeviceInfo()->serialNumber();
            ctx.pipeline = std::make_shared<ob::Pipeline>(ctx.device);


            auto config_stream = std::make_shared<ob::Config>();

            config_stream->enableVideoStream(OB_STREAM_COLOR, width, height, fps, OB_FORMAT_MJPG);

            config_stream->enableVideoStream(OB_STREAM_DEPTH, 512, 512, fps, OB_FORMAT_Y16);

            config_stream->enableVideoStream(OB_STREAM_IR, 512, 512, fps, OB_FORMAT_Y16);

            ctx.pipeline->start(config_stream);
            devices.push_back(ctx);

            std::cout << "デバイス" << i << " シリアル番号: " << ctx.serial_number << std::endl;

            // camera param
            try {
                OBCameraParam cameraParam = ctx.pipeline->getCameraParam();
                std::string s = ctx.serial_number + "_param.csv";
                cam_param.open(s);
                cam_param << "rotation matrix" << std::endl;
                cam_param << "rot[0]," << cameraParam.transform.rot[0] << std::endl;
                cam_param << "rot[1]," << cameraParam.transform.rot[1] << std::endl;
                cam_param << "rot[2]," << cameraParam.transform.rot[2] << std::endl;
                cam_param << "rot[3]," << cameraParam.transform.rot[3] << std::endl;
                cam_param << "rot[4]," << cameraParam.transform.rot[4] << std::endl;
                cam_param << "rot[5]," << cameraParam.transform.rot[5] << std::endl;
                cam_param << "rot[6]," << cameraParam.transform.rot[6] << std::endl;
                cam_param << "rot[7]," << cameraParam.transform.rot[7] << std::endl;
                cam_param << "rot[8]," << cameraParam.transform.rot[8] << std::endl;
                cam_param << "trans[0]," << cameraParam.transform.trans[0] << std::endl;
                cam_param << "trans[1]," << cameraParam.transform.trans[1] << std::endl;
                cam_param << "trans[2]," << cameraParam.transform.trans[2] << std::endl;
                cam_param << std::endl;
                cam_param << "rgb intricsic" << std::endl;
                cam_param << "cx," << cameraParam.rgbIntrinsic.cx << std::endl;
                cam_param << "cy," << cameraParam.rgbIntrinsic.cy << std::endl;
                cam_param << "fx," << cameraParam.rgbIntrinsic.fx << std::endl;
                cam_param << "fy," << cameraParam.rgbIntrinsic.fy << std::endl;
                cam_param << "height," << cameraParam.rgbIntrinsic.height << std::endl;
                cam_param << "width," << cameraParam.rgbIntrinsic.width << std::endl;
                cam_param << std::endl;
                cam_param << "rgb distortion" << std::endl;
                cam_param << "model," << cameraParam.rgbDistortion.model << std::endl;
                cam_param << "k1," << cameraParam.rgbDistortion.k1 << std::endl;
                cam_param << "k2," << cameraParam.rgbDistortion.k2 << std::endl;
                cam_param << "k3," << cameraParam.rgbDistortion.k3 << std::endl;
                cam_param << "k4," << cameraParam.rgbDistortion.k4 << std::endl;
                cam_param << "k5," << cameraParam.rgbDistortion.k5 << std::endl;
                cam_param << "k6," << cameraParam.rgbDistortion.k6 << std::endl;
                cam_param << "p1," << cameraParam.rgbDistortion.p1 << std::endl;
                cam_param << "p2," << cameraParam.rgbDistortion.p2 << std::endl;
                cam_param << std::endl;
                cam_param << "depth intricsic" << std::endl;
                cam_param << "cx," << cameraParam.depthIntrinsic.cx << std::endl;
                cam_param << "cy," << cameraParam.depthIntrinsic.cy << std::endl;
                cam_param << "fx," << cameraParam.depthIntrinsic.fx << std::endl;
                cam_param << "fy," << cameraParam.depthIntrinsic.fy << std::endl;
                cam_param << "height," << cameraParam.depthIntrinsic.height << std::endl;
                cam_param << "width," << cameraParam.depthIntrinsic.width << std::endl;
                cam_param << std::endl;
                cam_param << "depth distortion" << std::endl;
                cam_param << "model," << cameraParam.depthDistortion.model << std::endl;
                cam_param << "k1," << cameraParam.depthDistortion.k1 << std::endl;
                cam_param << "k2," << cameraParam.depthDistortion.k2 << std::endl;
                cam_param << "k3," << cameraParam.depthDistortion.k3 << std::endl;
                cam_param << "k4," << cameraParam.depthDistortion.k4 << std::endl;
                cam_param << "k5," << cameraParam.depthDistortion.k5 << std::endl;
                cam_param << "k6," << cameraParam.depthDistortion.k6 << std::endl;
                cam_param << "p1," << cameraParam.depthDistortion.p1 << std::endl;
                cam_param << "p2," << cameraParam.depthDistortion.p2 << std::endl;
                cam_param << std::endl;
                cam_param << "is mirrored" << std::endl;
                cam_param << "bool," << cameraParam.isMirrored << std::endl;
                cam_param << std::endl;
                cam_param.close();

            }
            catch (const ob::Error& e) {
                std::cerr << "Error: " << e.getMessage() << std::endl;
                //return 1;
            }

        }

        bool running = true;
        bool capturing = false;
        bool session_start = false;

        while (running) {

            //// GNSS IMU
            //gga = serialGetGgaData();
            //double time = correctTime(gga.utc_time);
            //double lat = correctAngle(gga.latitude);
            //double lon = correctAngle(gga.longitude);
            //std::cout << std::fixed << std::setprecision(2) << time << "," 
            //    << std::fixed << std::setprecision(8) << lat << "," 
            //    << std::fixed << std::setprecision(8) << lon << "," 
            //    << std::fixed << std::setprecision(3) << gga.antenna_height << ","
            //    << std::fixed << std::setprecision(0) << gga.status 
            //    << std::endl;

            //ymr = serialGetVnymrData();
            //std::cout << std::fixed << std::setprecision(2) << ymr.yaw << "," << ymr.pitch << "," << ymr.roll << std::endl;


            check_input(running, capturing, session_start);

            if (session_start) {
                std::time_t t = std::time(nullptr);
                std::tm tm;
                localtime_s(&tm, &t);
                char buf[100];
                std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
                current_session_dir = BASE_OUTPUT_DIR + "/" + buf;
                std::filesystem::create_directories(current_session_dir);

                // Record GNSS IMU
                std::string ofsname = current_session_dir + "/gnss_imu_record.txt";
                std::ofstream ofs(ofsname);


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

                    // GNSS IMU
                    gga = serialGetGgaData();
                    double time = correctTime(gga.utc_time);
                    double lat = correctAngle(gga.latitude);
                    double lon = correctAngle(gga.longitude);

                    ymr = serialGetVnymrData();
                    std::cout << std::fixed << std::setprecision(2) << time << ","
                        << std::fixed << std::setprecision(0) << gga.status << ","
                        << std::fixed << std::setprecision(2) << ymr.yaw << "," << ymr.pitch << "," << ymr.roll << std::endl;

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
                        if (elapsed >= interval_ms) {
                            save_images(frameSets, now, current_session_dir, devices,
                                ofs, gga, time, lat, lon, ymr);
                            last_save = now;
                        }
                    }

                    /* auto total_elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - start_time).count();
                     if (config.mode == CaptureMode::PERIODIC && total_elapsed >= config.duration_sec) {
                         std::cout << "指定時間に達しました\n";
                         capturing = false;
                     }*/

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

    return true;
}


void save_image(const SaveTask& task)
{
    const std::shared_ptr<ob::FrameSet>& frameSet = task.frame;
    const std::string& output_dir = task.current_session_dir;
    const std::shared_ptr<DeviceContext>& device = task.device;
    const std::string& gnsstime = task.gnsstime;

    auto now_sys = std::chrono::system_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now_sys.time_since_epoch()).count();
    std::time_t now_time_t = std::chrono::system_clock::to_time_t(now_sys);
    std::tm tm;
    localtime_s(&tm, &now_time_t);

    /*char timestamp[64];
    std::strftime(timestamp, sizeof(timestamp), "%Y%m%d_%H%M%S", &tm);
    int ms_part = ms % 1000;
    std::string time_str = std::string(timestamp) + std::to_string(ms_part);*/

    char timestamp[32];
    std::strftime(timestamp, sizeof(timestamp), "%H%M%S", &tm);

    int ms_part = static_cast<int>(ms % 1000);

    char time_str[16];
    std::snprintf(time_str, sizeof(time_str), "%s%03d", timestamp, ms_part);

    std::string filename_time(time_str);

    auto colorFrame = frameSet->colorFrame();
    auto depthFrame = frameSet->depthFrame();
    //auto irFrame = frameSet->irFrame();
    std::string device_name = device->serial_number;
    std::string device_dir = output_dir + "/" + device_name;

    std::string color_path = device_dir + "/" + time_str + "_" + gnsstime + "_color.jpg";
    if (colorFrame) {
        std::ofstream(color_path, std::ios::binary)
            .write(reinterpret_cast<const char*>(colorFrame->data()), colorFrame->dataSize());
    }
    else {
        std::string missed_file = device_dir + "/missed_frame.csv";
        std::ofstream ofs(missed_file, std::ios::app);
        ofs << time_str << "," << gnsstime << "," << color_path << std::endl;
        std::cout << "MISSED FRAME: " << color_path << std::endl;
    }

    std::string depth_path = device_dir + "/" + time_str + "_" + gnsstime + "_depth.y16";
    if (depthFrame) {
        std::ofstream(depth_path, std::ios::binary)
            .write(reinterpret_cast<const char*>(depthFrame->data()), depthFrame->dataSize());
    }
    else {
        std::string missed_file = device_dir + "/missed_frame.csv";
        std::ofstream ofs(missed_file, std::ios::app);
        ofs << time_str << "," << gnsstime << "," << depth_path << std::endl;
        std::cout << "MISSED FRAME: " << depth_path << std::endl;
        //std::cout << device_dir << " was missed" << std::endl;
    }

    //if (irFrame) {
    //    std::string ir_path = device_dir + "/" + time_str + "_" + _gnsstime + "_ir.y16";
    //    std::ofstream(ir_path, std::ios::binary)
    //        .write(reinterpret_cast<const char*>(irFrame->data()), irFrame->dataSize());
    //}

    // ---- タイミングログ (保存スレッド上で実行: ホットパスに影響なし) ----
    // systemTimeStamp(): SDKがフレーム受信時に付与するホスト時刻[ms epoch]
    uint64_t color_sys_ms = colorFrame ? colorFrame->systemTimeStamp() : 0;
    uint64_t depth_sys_ms = depthFrame ? depthFrame->systemTimeStamp() : 0;

    std::string log_path = device_dir + "/trigger_log.csv";
    bool write_header = !std::filesystem::exists(log_path);
    std::ofstream log(log_path, std::ios::app);
    if (write_header) {
        log << "save_pc,gnsstime,recv_tod_s,color_tod_s,depth_tod_s,color_sys_ms,can_ts_ms,trigger,drained,save_queue" << std::endl;
    }
    log << filename_time << ","
        << gnsstime << ","
        << std::fixed << std::setprecision(3) << task.recv_tod_s << ","
        << std::fixed << std::setprecision(3) << epochMsToTodSeconds(color_sys_ms) << ","
        << std::fixed << std::setprecision(3) << epochMsToTodSeconds(depth_sys_ms) << ","
        << color_sys_ms << ","
        << task.can_ts_ms << ","
        << task.trigger_count << ","
        << task.drained << ","
        << task.queue_size << std::endl;

}

bool canRecvLoop() {

    std::string canusbID;
    const int size = 256;
    char szID[size];    
    if (canusb_getFirstAdapter(szID, size) < 0) {
        std::cout << "CANNOT get first CAN-USB adapter" << std::endl;
        return false;
    }
    else {
        canusbID = szID;
    }
    //LPCSTR szID = canusbID.c_str(); // Serial number for adapter or NULL to open the first found.
    

    // Directly use lawicel API
    LPCSTR szBitrate = "500"; // "500" for 500kbps
    _u32 acceptance_code = CANUSB_ACCEPTANCE_CODE_ALL;
    _u32 acceptance_mask = CANUSB_ACCEPTANCE_MASK_ALL;
    // 非ブロッキング読み + アダプタタイムスタンプ付与 (FIFOを読み切るため BLOCK は使わない)
    _u32 flags = CANUSB_FLAG_TIMESTAMP;
    CANHANDLE hCAN = canusb_Open(szID, szBitrate, acceptance_code, acceptance_mask, flags);
    if (hCAN < 1) {
        std::cout << "Cannot open CAN-USB" << std::endl;
        return false;
    }
    else {
        std::cout << "Successfully open CAN-USB: " << canusbID << std::endl;
    }

    // Added timeout
    _u32 receiveTimeout = 1000;
    _u32 transmitTimeout = 1000;
    canusb_SetTimeouts(hCAN, receiveTimeout, transmitTimeout);

    

    auto last_status_check = std::chrono::steady_clock::now();

    while (_running.load()) {

        CANMsg msg = { 0 };
        CANMsg latest = { 0 };
        bool gotTime = false;
        int drained = 0;

        // ---- FIFOを空になるまで読み切り、最新の 0xC1 だけを採用 ----
        // drained がそのまま「受信バッファの滞留量」の実測値になる
        while (canusb_Read(hCAN, &msg) > 0) {
            drained++;
            if (msg.id == 0x000000C1) { // [0]-[3] gnss time (*0.01[s]), [5] finish or not
                latest = msg;
                gotTime = true;
            }
            if (drained >= 100000) break; // 安全弁
        }

        if (gotTime) {

            unsigned int uiTime =
                (static_cast<unsigned int>(latest.data[0])) |
                (static_cast<unsigned int>(latest.data[1]) << 8) |
                (static_cast<unsigned int>(latest.data[2]) << 16) |
                (static_cast<unsigned int>(latest.data[3]) << 24);

            double fTime = static_cast<double>(uiTime) / 100.0;

            std::ostringstream oss;
            oss << std::fixed << std::setprecision(2) << fTime;

            auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();

            {
                std::lock_guard<std::mutex> lock(_mtx);
                _gnsstime = oss.str();
                _recv_tod_s = epochMsToTodSeconds(static_cast<uint64_t>(now_ms));
                _last_drained = drained;
                _can_ts_ms = latest.timestamp;
                _trigger_count++;          // ★ トリガー発火 (0xC1受信時のみ)
                _camera_done_count = 0;    // ★ カメラ完了カウンタをリセット
            }
            _cv.notify_all();  // ★ カメラスレッドを同時に起動

            if (drained > 1) {
                std::cout << "[CAN] drained " << drained
                    << " msgs (backlog!), gnsstime=" << oss.str() << std::endl;
            }

            _finish = (latest.data[5] == 0x00);
        }
        else if (drained == 0) {
            // 新着なし: 1msだけ待って再ポーリング (10Hz周期に対し十分短い)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        // ---- 1秒周期でアダプタ状態を確認 (FIFOフル/オーバーラン検出) ----
        auto now = std::chrono::steady_clock::now();
        if (now - last_status_check >= std::chrono::seconds(1)) {
            last_status_check = now;
            int st = canusb_Status(hCAN);
            if (st > 0 && (st & (CANSTATUS_RECEIVE_FIFO_FULL | CANSTATUS_DATA_OVERRUN))) {
                std::cout << "[CAN] WARNING status=0x" << std::hex << st << std::dec
                    << ((st & CANSTATUS_RECEIVE_FIFO_FULL) ? " RX_FIFO_FULL" : "")
                    << ((st & CANSTATUS_DATA_OVERRUN) ? " DATA_OVERRUN" : "")
                    << std::endl;
            }
        }

        if (_finish == true) {
            std::cout << "Break CAN loop" << std::endl;
            break;
        }



    }

    return true;

}

bool captureLoop(std::shared_ptr<DeviceContext> device, int device_count) {

    const std::string BASE_OUTPUT_DIR = getExeDir();
    std::time_t t = std::time(nullptr);
    std::tm tm;
    localtime_s(&tm, &t);
    char buf[100];
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
    std::string current_session_dir = BASE_OUTPUT_DIR + "/" + buf;
    std::filesystem::create_directories(current_session_dir);


    std::string dev_dir = current_session_dir + "/" + device->serial_number;
    std::filesystem::create_directories(dev_dir);
    
    std::cout << "撮影待ち受け開始: " << current_session_dir << std::endl;

    
    //auto last_save = start_time;

    uint64_t my_trigger = 0;
    int diff = 0;

    while (_running.load()) {

        auto start_time = std::chrono::steady_clock::now();
        
        // ---- CANトリガー待ち ----
        std::string gnss_copy;
        double recv_tod_copy = 0.0;
        int drained_copy = 0;
        _u32 can_ts_copy = 0;
        {
           // std::cout << "[" << device->serial_number << "] " << "Waiting for CAN frame..." << std::endl;
            std::unique_lock<std::mutex> lock(_mtx);
            _cv.wait(lock, [&] {return _trigger_count > my_trigger; });

            uint64_t old_trigger = my_trigger;
            uint64_t new_trigger = _trigger_count;

            diff = (new_trigger - old_trigger);

            my_trigger = _trigger_count;

            // トリガーと同一ロック内で受信情報を取得 (レース解消)
            gnss_copy = _gnsstime;
            recv_tod_copy = _recv_tod_s;
            drained_copy = _last_drained;
            can_ts_copy = _can_ts_ms;

            lock.unlock();
        }

        auto middle_time = std::chrono::steady_clock::now();

        //std::shared_ptr<ob::FrameSet> latestFrame;

        //auto frame = device.pipeline->waitForFrames(50);
        //latestFrame = frame;

        //while (true) {

        //    auto frame = device.pipeline->waitForFrames(1);

        //    if (!frame)
        //        break;

        //    latestFrame = frame;
        //}

        std::shared_ptr<ob::FrameSet> latestFrame;
        {
            std::lock_guard<std::mutex> lock(device->frameMtx);
            latestFrame = device->latestFrame;
        }
        
        if (!latestFrame) {
            std::cout << "[" << device->serial_number << "] " << "cannot get frame" << std::endl;
            //break;
        }
        else {

            auto save_start = std::chrono::steady_clock::now();

            // old
            //save_image(latestFrame, current_session_dir, device);

            SaveTask task;
            task.frame = latestFrame;
            task.current_session_dir = current_session_dir;
            task.device = device;
            task.gnsstime = gnss_copy;
            task.recv_tod_s = recv_tod_copy;
            task.can_ts_ms = can_ts_copy;
            task.trigger_count = my_trigger;
            task.drained = drained_copy;
            {
                std::lock_guard<std::mutex> lock(g_save_mtx);
                task.queue_size = g_save_queue.size();
                g_save_queue.push(task);
            }
            g_save_cv.notify_one();

            
            auto save_end = std::chrono::steady_clock::now();

           /* std::cout
                << "[" << device->serial_number << "] "
                << "save="
                << std::chrono::duration_cast<std::chrono::milliseconds>(
                    save_end - save_start).count()
                << " ms"
                << std::endl;*/

            /*std::cout << "Exposure: "
                << device->device->getIntProperty(
                    OB_PROP_COLOR_EXPOSURE_INT)
                << std::endl;*/

            //std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        

        // ---- カメラ完了カウンタをインクリメント ----
        //bool last_camera = false;
        {
            std::lock_guard<std::mutex> lock(_mtx);
            _camera_done_count++;

            //if (_camera_done_count == device_count) {
            //    // ★ 最後のカメラが終わった
            //    _can_trigger = false;
            //    last_camera = true;
            //}
        }

       

        auto end_time = std::chrono::steady_clock::now();

        auto elapsed_total = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
        auto elapsed_before_can_recv = middle_time - start_time;
        auto elapsed_after_can_recv = end_time - middle_time;

        if (diff > 1 || _trigger_count % 100 == 0 || elapsed_total > 150) {
            std::cout
                << "[" << device->serial_number << "] "
                << " new=" << _trigger_count
                << " diff=" << diff
                << " elapsed[ms]: " << elapsed_total
                << std::endl;
        }

       /* std::cout << "Elapsed time: can wait + image save = total: " 
            << std::chrono::duration<double>(elapsed_before_can_recv).count() 
            << " + " 
            << std::chrono::duration<double>(elapsed_after_can_recv).count()
            << " + "
            << std::chrono::duration<double>(elapsed_total).count()
            << " s" << std::endl;*/

        if (_finish == true) {
            std::cout << "Break loop: " << device->serial_number << std::endl;
            break;
        }

    }
    

    device->pipeline->stop();

    return true;

}

void saveThread()
{
    while (true) {

        SaveTask task;

        {
            std::unique_lock<std::mutex> lock(g_save_mtx);

            g_save_cv.wait(lock, [] {
                return !g_save_queue.empty() || !_running.load();
                });

            if (!_running.load() && g_save_queue.empty()) {
                break;
            }

            task = g_save_queue.front();
            g_save_queue.pop();
        }

        try {

            save_image(task);

        }
        catch (const std::exception& e) {

            std::cerr
                << "saveThread error: "
                << e.what()
                << std::endl;
        }
    }

    std::cout << "Save thread finished." << std::endl;
}

bool CanTriggerCapture(int device_count) {

    const std::string BASE_OUTPUT_DIR = getExeDir();
    std::string current_session_dir;

    uint32_t width = 3840, height = 2160, fps = 15;
    uint32_t width_ir = 512, height_ir = 512;

    std::cout << "CAN trigger capture mode! "<< std::endl;
    std::cout << "デバイス数: " << device_count << std::endl;
    std::cout << "撮影モード: " << width << " x " << height << " " << fps << " fps" << std::endl;
    std::cout << "保存先: " << BASE_OUTPUT_DIR << std::endl;
    
    std::filesystem::create_directories(BASE_OUTPUT_DIR);

    ob::Context sdkCtx;
    //sdkCtx.setLoggerSeverity(OB_LOG_SEVERITY_WARN);
    sdkCtx.setLoggerSeverity(OB_LOG_SEVERITY_ERROR);
    
    std::ofstream cam_param;

    try {
        auto devList = sdkCtx.queryDeviceList();
        if (devList->deviceCount() < device_count) {
            throw std::runtime_error("接続デバイスが不足しています: "
                + std::to_string(devList->deviceCount()) + "/" + std::to_string(device_count));
        }

        //std::vector<DeviceContext> devices;
        std::vector<std::shared_ptr<DeviceContext>> devices;

        for (int i = 0; i < device_count; ++i) {
            
            //DeviceContext devCtx;

            auto devCtx = std::make_shared<DeviceContext>();

            devices.push_back(devCtx);

            devCtx->device = devList->getDevice(i);
            devCtx->serial_number = devCtx->device->getDeviceInfo()->serialNumber();
            devCtx->pipeline = std::make_shared<ob::Pipeline>(devCtx->device);

            auto config_stream = std::make_shared<ob::Config>();

            config_stream->enableVideoStream(OB_STREAM_COLOR, width, height, fps, OB_FORMAT_MJPG);

            config_stream->enableVideoStream(OB_STREAM_DEPTH, width_ir, height_ir, fps, OB_FORMAT_Y16);

            //config_stream->enableVideoStream(OB_STREAM_IR, width_ir, height_ir, fps, OB_FORMAT_Y16);

            //devCtx.pipeline->start(config_stream);
            devCtx->pipeline->start(
                config_stream,
                [devCtx](std::shared_ptr<ob::FrameSet> frameSet)
                {
                    std::lock_guard<std::mutex> lock(devCtx->frameMtx);

                    devCtx->latestFrame = frameSet;
                });
            
            //devices.push_back(devCtx);

            std::cout << "デバイス" << i << " シリアル番号: " << devCtx->serial_number << std::endl;

            // camera param
            try {
                OBCameraParam cameraParam = devCtx->pipeline->getCameraParam();
                std::string s = devCtx->serial_number + "_param.csv";
                cam_param.open(s);
                cam_param << "rotation matrix" << std::endl;
                cam_param << "rot[0]," << cameraParam.transform.rot[0] << std::endl;
                cam_param << "rot[1]," << cameraParam.transform.rot[1] << std::endl;
                cam_param << "rot[2]," << cameraParam.transform.rot[2] << std::endl;
                cam_param << "rot[3]," << cameraParam.transform.rot[3] << std::endl;
                cam_param << "rot[4]," << cameraParam.transform.rot[4] << std::endl;
                cam_param << "rot[5]," << cameraParam.transform.rot[5] << std::endl;
                cam_param << "rot[6]," << cameraParam.transform.rot[6] << std::endl;
                cam_param << "rot[7]," << cameraParam.transform.rot[7] << std::endl;
                cam_param << "rot[8]," << cameraParam.transform.rot[8] << std::endl;
                cam_param << "trans[0]," << cameraParam.transform.trans[0] << std::endl;
                cam_param << "trans[1]," << cameraParam.transform.trans[1] << std::endl;
                cam_param << "trans[2]," << cameraParam.transform.trans[2] << std::endl;
                cam_param << std::endl;
                cam_param << "rgb intricsic" << std::endl;
                cam_param << "cx," << cameraParam.rgbIntrinsic.cx << std::endl;
                cam_param << "cy," << cameraParam.rgbIntrinsic.cy << std::endl;
                cam_param << "fx," << cameraParam.rgbIntrinsic.fx << std::endl;
                cam_param << "fy," << cameraParam.rgbIntrinsic.fy << std::endl;
                cam_param << "height," << cameraParam.rgbIntrinsic.height << std::endl;
                cam_param << "width," << cameraParam.rgbIntrinsic.width << std::endl;
                cam_param << std::endl;
                cam_param << "rgb distortion" << std::endl;
                cam_param << "model," << cameraParam.rgbDistortion.model << std::endl;
                cam_param << "k1," << cameraParam.rgbDistortion.k1 << std::endl;
                cam_param << "k2," << cameraParam.rgbDistortion.k2 << std::endl;
                cam_param << "k3," << cameraParam.rgbDistortion.k3 << std::endl;
                cam_param << "k4," << cameraParam.rgbDistortion.k4 << std::endl;
                cam_param << "k5," << cameraParam.rgbDistortion.k5 << std::endl;
                cam_param << "k6," << cameraParam.rgbDistortion.k6 << std::endl;
                cam_param << "p1," << cameraParam.rgbDistortion.p1 << std::endl;
                cam_param << "p2," << cameraParam.rgbDistortion.p2 << std::endl;
                cam_param << std::endl;
                cam_param << "depth intricsic" << std::endl;
                cam_param << "cx," << cameraParam.depthIntrinsic.cx << std::endl;
                cam_param << "cy," << cameraParam.depthIntrinsic.cy << std::endl;
                cam_param << "fx," << cameraParam.depthIntrinsic.fx << std::endl;
                cam_param << "fy," << cameraParam.depthIntrinsic.fy << std::endl;
                cam_param << "height," << cameraParam.depthIntrinsic.height << std::endl;
                cam_param << "width," << cameraParam.depthIntrinsic.width << std::endl;
                cam_param << std::endl;
                cam_param << "depth distortion" << std::endl;
                cam_param << "model," << cameraParam.depthDistortion.model << std::endl;
                cam_param << "k1," << cameraParam.depthDistortion.k1 << std::endl;
                cam_param << "k2," << cameraParam.depthDistortion.k2 << std::endl;
                cam_param << "k3," << cameraParam.depthDistortion.k3 << std::endl;
                cam_param << "k4," << cameraParam.depthDistortion.k4 << std::endl;
                cam_param << "k5," << cameraParam.depthDistortion.k5 << std::endl;
                cam_param << "k6," << cameraParam.depthDistortion.k6 << std::endl;
                cam_param << "p1," << cameraParam.depthDistortion.p1 << std::endl;
                cam_param << "p2," << cameraParam.depthDistortion.p2 << std::endl;
                cam_param << std::endl;
                cam_param << "is mirrored" << std::endl;
                cam_param << "bool," << cameraParam.isMirrored << std::endl;
                cam_param << std::endl;
                cam_param.close();

            }
            catch (const ob::Error& e) {
                std::cerr << "Error: " << e.getMessage() << std::endl;
                //return 1;
            }

        }


        std::vector<std::thread> threads;
        threads.reserve(device_count + 1);

        // デバイスごとの captureLoop スレッド
        for (int i = 0; i < device_count; ++i) {
            auto device = devices[i];

            threads.emplace_back( // exists param 
                [device, device_count]()
                {
                    captureLoop(device, device_count);
                });
        }
        
        // ★ canRecvLoop のスレッドを追加
        threads.emplace_back(canRecvLoop); // no param

        // add save thread
        threads.emplace_back(saveThread);

        // 全スレッドの終了を待つ
        for (auto& t : threads) {
            if (t.joinable()) {
                t.join();
            }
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

    return true;

}

int capture() {

    // Read txt
    std::ifstream infile("config.txt");
    if (!infile.is_open()) {
        std::cerr << "config.txtファイルが開けません\n";
        return -1;
    }

    std::string line;
    bool gnssConnect = false;
    int gnssCom = -1;
    bool imuConnect = false;
    int imuCom = -1;
    int device_count = 3;
    bool useCAN = false;

    while (std::getline(infile, line)) {
        // 空行や異常行をスキップ
        if (line.empty()) continue;

        std::istringstream ss(line);
        std::string key, subkey, colon, value;
        ss >> key >> subkey >> colon >> value;
        if (colon != ":") continue; // コロンがない行はスキップ

        if (key == "GNSS" || key == "IMU") {
            // GNSS Connect / GNSS COM / IMU Connect / IMU COM
            if (key == "GNSS" && subkey == "Connect") gnssConnect = (value == "true");
            else if (key == "GNSS" && subkey == "COM") gnssCom = std::stoi(value);
            else if (key == "IMU" && subkey == "Connect") imuConnect = (value == "true");
            else if (key == "IMU" && subkey == "COM") imuCom = std::stoi(value);
        }
        if (key == "Device") device_count = std::stoi(value);
        if (key == "CAN") useCAN = (value == "true");
    }

    if (useCAN == true) {
        CanTriggerCapture(device_count);
    }
    else {
        traditionalCapture(gnssCom, imuCom, gnssConnect, imuConnect, device_count);
    }
   
}



//int readY16() {
//
//    std::string filename = "F:/Dropbox/Public/Program/Femto/x64/Debug/20251103_142942/CL8R353002C/20251103_14294361_depth.y16"; // ファイルパス
//    const int width = 512;
//    const int height = 512;
//
//    // ファイル読み込み
//    std::ifstream file(filename, std::ios::binary);
//    if (!file.is_open()) {
//        std::cerr << "ファイル読み込み失敗: " << filename << std::endl;
//        return -1;
//    }
//
//    std::vector<uint16_t> buffer(width * height);
//    file.read(reinterpret_cast<char*>(buffer.data()), buffer.size() * sizeof(uint16_t));
//    file.close();
//
//    // OpenCVのMatに格納
//    cv::Mat img(height, width, CV_16UC1, buffer.data());
//
//    // 16bitを8bitにスケール（表示用）
//    cv::Mat img8;
//    img.convertTo(img8, CV_8UC1, 255.0 / 65535.0);
//
//    // グレースケール表示
//    cv::imshow("Y16 grayscale", img8);
//    cv::waitKey(0);
//    cv::destroyAllWindows();
//
//    return 0;
//}

int main() {

    capture();

    //readY16();

    return 0;
}
