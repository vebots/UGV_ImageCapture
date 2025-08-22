
// Femto Multi-Cam Sync Capture
// Updated to support JSON device list (up to 6 devices)

#include <fstream>
#include <chrono>
#include <thread>
#include <iostream>
#include <string>
#include <filesystem>
#include <ctime>
#include <conio.h>
#include <vector>
#include <memory>
#include "ObSensor.hpp"
#include "ObTypes.h"
#include "serial_read.h"
#include "cJSON.h"
#include <map>
#include <algorithm>
#include <mutex>
#include <condition_variable>
#include <functional>     
#include <windows.h>
#include <iostream>



#if defined(WIN32) || defined(_WIN32) || defined(__WIN32__) || defined(__NT__)
#else
#include <strings.h>
#endif

#define MAX_DEVICE_COUNT 9
#define CONFIG_FILE "C:\Users\stkhr\source\repos\satakeharuka\fento_2\x64\Debug\fento2_setting.json"





enum class CaptureMode {
    PERIODIC,
    MANUAL
};



struct DeviceSyncConfig {
    std::string sn;
    ob_multi_device_sync_mode syncMode = OB_MULTI_DEVICE_SYNC_MODE_STANDALONE;
    int depthDelayUs = 0;
    int colorDelayUs = 0;
    int trigger2ImageDelayUs = 0;
    bool triggerOutEnable = false;
    int triggerOutDelayUs = 0;
    int framesPerTrigger = 0;
};


struct CaptureConfig {
    CaptureMode mode = CaptureMode::PERIODIC;
    int interval_ms = 100;
    int duration_sec = 100;
    std::vector<DeviceSyncConfig> device_settings;
};




// JSONから同期設定を読み込む
bool loadMultiDeviceSyncConfig(
    const std::string& jsonFilePath,
    CaptureConfig& config
) {
    std::ifstream ifs(jsonFilePath); //ここでjsonファイルを開く
    if (!ifs.is_open()) {
        std::cerr << "JSONファイルを開けません: " << jsonFilePath << std::endl;
        return false;
    }
    std::string jsonStr((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    cJSON* root = cJSON_Parse(jsonStr.c_str());
    if (!root) {
        std::cerr << "JSONパースエラー\n";
        return false;
    }

    // devices 配列の読み込み
    cJSON* devices = cJSON_GetObjectItem(root, "devices");
    if (!cJSON_IsArray(devices)) {
        std::cerr << "devices 配列が見つかりません\n";
        cJSON_Delete(root);
        return false;
    }

    int devCount = cJSON_GetArraySize(devices);
    for (int i = 0; i < devCount; ++i) {
        cJSON* devObj = cJSON_GetArrayItem(devices, i);
        if (!cJSON_IsObject(devObj)) continue;

        DeviceSyncConfig ds;

        // sn
        cJSON* snItem = cJSON_GetObjectItem(devObj, "sn");
        if (cJSON_IsString(snItem)) {
            ds.sn = snItem->valuestring;
        }
        else {
            continue;
        }

        // syncConfig
        cJSON* syncCfg = cJSON_GetObjectItem(devObj, "syncConfig");
        if (cJSON_IsObject(syncCfg)) {
            cJSON* modeItem = cJSON_GetObjectItem(syncCfg, "syncMode");
            if (cJSON_IsString(modeItem)) {
                std::string modeStr = modeItem->valuestring;
                if (modeStr == "OB_MULTI_DEVICE_SYNC_MODE_PRIMARY")
                    ds.syncMode = OB_MULTI_DEVICE_SYNC_MODE_PRIMARY;
                else if (modeStr == "OB_MULTI_DEVICE_SYNC_MODE_SECONDARY")
                    ds.syncMode = OB_MULTI_DEVICE_SYNC_MODE_SECONDARY;
                else
                    ds.syncMode = OB_MULTI_DEVICE_SYNC_MODE_STANDALONE;
            }

            cJSON* depthDelayItem = cJSON_GetObjectItem(syncCfg, "depthDelayUs");
            if (cJSON_IsNumber(depthDelayItem)) {
                ds.depthDelayUs = depthDelayItem->valueint;
            }
            else {
                std::cerr << "[WARN] depthDelayUs not found or not a number, default=0" << std::endl;
                ds.depthDelayUs = 0; // デフォルト
            }

        
            cJSON* colorDelayItem = cJSON_GetObjectItem(syncCfg, "colorDelayUs");
            if (cJSON_IsNumber(colorDelayItem))
                ds.colorDelayUs = colorDelayItem->valueint;

            cJSON* trigger2ImageDelayItem = cJSON_GetObjectItem(syncCfg, "trigger2ImageDelayUs");
            if (cJSON_IsNumber(trigger2ImageDelayItem))
                ds.trigger2ImageDelayUs = trigger2ImageDelayItem->valueint;

            cJSON* triggerOutEnableItem = cJSON_GetObjectItem(syncCfg, "triggerOutEnable");
            if (cJSON_IsBool(triggerOutEnableItem))
                ds.triggerOutEnable = cJSON_IsTrue(triggerOutEnableItem);

            cJSON* triggerOutDelayItem = cJSON_GetObjectItem(syncCfg, "triggerOutDelayUs");
            if (cJSON_IsNumber(triggerOutDelayItem))
                ds.triggerOutDelayUs = triggerOutDelayItem->valueint;

            cJSON* framesPerTriggerItem = cJSON_GetObjectItem(syncCfg, "framesPerTrigger");
            if (cJSON_IsNumber(framesPerTriggerItem))
                ds.framesPerTrigger = framesPerTriggerItem->valueint;
        }
        config.device_settings.push_back(ds);
    }

    cJSON_Delete(root);
    return true;
}

// ハード同期 or ソフト同期を判定するフラグ
bool g_useHardwareSync = true;

struct DeviceContext {
    std::shared_ptr<ob::Device> device;
    std::shared_ptr<ob::Pipeline> pipeline;
    std::string serial_number;
    std::string name;
    bool isDummy = false;
};


//同期設定
void configure_sync_mode_auto(std::shared_ptr<ob::Device> device,
    const DeviceSyncConfig& cfg,
    bool useHardware) {
    ob_multi_device_sync_config syncConfig = {};
    if (useHardware) {
        // JSONで指定された Primary/Secondary をそのまま使う
        syncConfig.syncMode = cfg.syncMode;
        syncConfig.depthDelayUs = cfg.depthDelayUs;
        syncConfig.colorDelayUs = cfg.colorDelayUs;
        syncConfig.trigger2ImageDelayUs = cfg.trigger2ImageDelayUs;
        syncConfig.triggerOutEnable = cfg.triggerOutEnable;
        syncConfig.triggerOutDelayUs = cfg.triggerOutDelayUs;
        syncConfig.framesPerTrigger = cfg.framesPerTrigger;
    }
    else {
        // ハード同期なし → 全部 Standalone
        syncConfig.syncMode = OB_MULTI_DEVICE_SYNC_MODE_STANDALONE;
    }
    device->setMultiDeviceSyncConfig(syncConfig);
}

void save_images(const std::vector<std::shared_ptr<ob::FrameSet>>& frameSets,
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
        std::string device_dir = output_dir + "/" + devices[i].serial_number;
        std::string time_str = std::string(timestamp) + std::to_string(ms_part);

        if (colorFrame) {
            std::ofstream(device_dir + "/" + time_str + "_color.jpg", std::ios::binary)
                .write(reinterpret_cast<const char*>(colorFrame->data()), colorFrame->dataSize());
        }
        if (depthFrame) {
            std::ofstream(device_dir + "/" + time_str + "_depth.bin", std::ios::binary)
                .write(reinterpret_cast<const char*>(depthFrame->data()), depthFrame->dataSize());
        }
        if (irFrame) {
            std::ofstream(device_dir + "/" + time_str + "_ir.jpg", std::ios::binary)
                .write(reinterpret_cast<const char*>(irFrame->data()), irFrame->dataSize());
        }
    }
}

void check_input(bool& running, bool& capturing, bool& session_start) {
    if (_kbhit()) {
        int ch = _getch();
        if (ch == 'q') running = false;
        else if (ch == ' ') {
            capturing = false;
            std::cout << "\n撮影停止\n";
        }
        else if ((ch == '\r' || ch == '\n') && !capturing) {
            session_start = true;
        }
    }
}

int main(int argc, char** argv) {
    std::vector<DeviceContext> devices;
    char buffer[MAX_PATH];
    GetCurrentDirectoryA(MAX_PATH, buffer);
    std::cout << "Current Directory: " << buffer << std::endl;

    for (int i = 0; i < argc; ++i) {// argv の中身をすべて確認
        std::cout << "argv[" << i << "] = " << argv[i] << std::endl;
    }
    std::cout << "=== MultiDeviceSync starting ===" << std::endl;

    // コマンドライン引数のチェックを最初に行う**
    if (argc < 3 || std::string(argv[1]) != "--config") {
        std::cerr << "使い方: " << argv << " --config config.json\n";
        return 1;
    }

    //dllの存在チェック
  

    if (!std::filesystem::exists("extensions/frameprocessor/ob_frame_processor.dll")) {
        std::cerr << "[ERROR] Missing ob_frame_processor.dll" << std::endl;
    }
    if (!std::filesystem::exists("extensions/depthengine/depthengine.dll")) {
        std::cerr << "[ERROR] Missing depthengine.dll" << std::endl;
    }
 
    CaptureConfig config;
    if (!loadMultiDeviceSyncConfig(argv[2], config)) {
        return 1;
    }

    const std::string BASE_OUTPUT_DIR = "C:/Users/stkhr/Desktop/Femto_Captures";//stkhr or user
   
    try {
        std::filesystem::create_directories(BASE_OUTPUT_DIR);
    }
    catch (const std::filesystem::filesystem_error& e) {
        std::cerr << "出力ディレクトリ作成エラー: " << e.what() << std::endl;
        return 1;
    }
    std::filesystem::create_directories(BASE_OUTPUT_DIR);

    ob::Context ctx;
    ctx.setLoggerSeverity(OB_LOG_SEVERITY_WARN);

    try {
        //カメラの接続チェック
        bool allowNoCamera = false;

        auto devList = ctx.queryDeviceList();

        if (devList->deviceCount() == 0) {
            std::cerr << "カメラが接続されていません → ダミーモード\n";

            allowNoCamera = true;

            // ダミーデバイスのセット（2台）
            DeviceContext dummy1;
            dummy1.device = nullptr;
            dummy1.pipeline = nullptr;
            dummy1.serial_number = "DUMMY_SN_001";
            dummy1.name = "DUMMY_DEVICE_1";
            dummy1.isDummy = true;
            devices.push_back(dummy1);

            DeviceContext dummy2;
            dummy2.device = nullptr;
            dummy2.pipeline = nullptr;
            dummy2.serial_number = "DUMMY_SN_002";
            dummy2.name = "DUMMY_DEVICE_2";
            dummy2.isDummy = true;
            devices.push_back(dummy2);
        }

        // ここでデバイス不足の例外をスキップ
        std::cerr << "allowNoCamera = " << allowNoCamera << std::endl;

        if (!allowNoCamera) {
            for (size_t i = 0; i < config.device_settings.size(); ++i) {
                const auto& devCfg = config.device_settings[i];
                bool found = false;
                for (size_t j = 0; j < devList->deviceCount(); ++j) {
                    auto dev = devList->getDevice(j);
                    std::string sn = dev->getDeviceInfo()->serialNumber();
                    if (sn == devCfg.sn) {
                        DeviceContext dctx;
                        dctx.device = dev;
                        dctx.serial_number = sn;
                        dctx.name = dev->getDeviceInfo()->name();
                        dctx.pipeline = std::make_shared<ob::Pipeline>(dctx.device);

                        configure_sync_mode_auto(dctx.device, devCfg, true);

                        auto cfg = std::make_shared<ob::Config>();
                        cfg->enableStream(dctx.pipeline->getStreamProfileList(OB_SENSOR_COLOR)->getProfile(OB_PROFILE_DEFAULT));
                        cfg->enableStream(dctx.pipeline->getStreamProfileList(OB_SENSOR_DEPTH)->getProfile(OB_PROFILE_DEFAULT));
                        cfg->enableStream(dctx.pipeline->getStreamProfileList(OB_SENSOR_IR)->getProfile(OB_PROFILE_DEFAULT));

                        dctx.pipeline->start(cfg);
                        devices.push_back(dctx);
                        found = true;
                        break;
                    }
                }
                if (!found) {
                    std::cerr << "警告: シリアル番号 " << devCfg.sn << " のデバイスが見つかりません\n";
                }
            }
        }
        else {
            // ダミーデバイス時は既に devices に 2台入っているので何もしない
        }


        


        
        for (size_t i = 0; i < config.device_settings.size(); ++i) {
            const auto& devCfg = config.device_settings[i];
            bool found = false;
            for (size_t j = 0; j < devList->deviceCount(); ++j) {
                auto dev = devList->getDevice(j);
                std::string sn = dev->getDeviceInfo()->serialNumber();
                if (sn == devCfg.sn) {
                    DeviceContext dctx;
                    dctx.device = dev;
                    dctx.serial_number = sn;
                    dctx.name = dev->getDeviceInfo()->name();
                    dctx.pipeline = std::make_shared<ob::Pipeline>(dctx.device);

                    // ★ 最初はハード同期として設定
                    configure_sync_mode_auto(dctx.device, devCfg, true);

                    auto cfg = std::make_shared<ob::Config>();
                    cfg->enableStream(dctx.pipeline->getStreamProfileList(OB_SENSOR_COLOR)->getProfile(OB_PROFILE_DEFAULT));
                    cfg->enableStream(dctx.pipeline->getStreamProfileList(OB_SENSOR_DEPTH)->getProfile(OB_PROFILE_DEFAULT));
                    cfg->enableStream(dctx.pipeline->getStreamProfileList(OB_SENSOR_IR)->getProfile(OB_PROFILE_DEFAULT));

                    dctx.pipeline->start(cfg);
                    devices.push_back(dctx);
                    std::cout << "デバイス [" << dctx.serial_number << "] モード: "
                        << (devCfg.syncMode == OB_MULTI_DEVICE_SYNC_MODE_PRIMARY ? "PRIMARY" :
                            devCfg.syncMode == OB_MULTI_DEVICE_SYNC_MODE_SECONDARY ? "SECONDARY" : "STANDALONE")
                        << "\n";
                    found = true;
                    break;
                }
            }
            if (!found) {
                std::cerr << "警告: シリアル番号 " << devCfg.sn << " のデバイスが見つかりません\n";
            }
        }
        // --- ★ 同期ハブがあるか簡易テスト ---
        {
            bool all_ok = true;
            for (auto& dev : devices) {   // ← vector なので直接アクセス
                if (dev.isDummy) {
                    std::cout << "[INFO] Device " << dev.serial_number
                        << " is dummy, skipping sync check." << std::endl;
                    continue;
                }

                try {
                    auto frames = dev.pipeline->waitForFrames(500);
                    if (!frames) {
                        std::cerr << "[WARN] Device " << dev.serial_number
                            << " failed to get frames during sync check." << std::endl;
                    }
                    else {
                        std::cout << "[INFO] Device " << dev.serial_number
                            << " sync check passed." << std::endl;
                    }
                }
                catch (const ob::Error& e) {
                    std::cerr << "[ERROR] Device " << dev.serial_number
                        << " sync check failed: " << e.getMessage() << std::endl;
                }
            }
        }

        bool running = true, capturing = false, session_start = false;
        std::string current_session_dir;

        while (running) {
            check_input(running, capturing, session_start);
            if (session_start) {
                char buf[100];
                std::time_t t = std::time(nullptr);
                std::tm tm;
                localtime_s(&tm, &t);
                std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
                current_session_dir = BASE_OUTPUT_DIR + "/" + buf;
                std::filesystem::create_directories(current_session_dir);
                for (auto& dev : devices)
                    std::filesystem::create_directories(current_session_dir + "/" + dev.serial_number);

                capturing = true;
                session_start = false;
                auto start_time = std::chrono::steady_clock::now();
                auto last_save = start_time;

                while (capturing && running) {
                    check_input(running, capturing, session_start);
                    std::vector<std::shared_ptr<ob::FrameSet>> frames;
                    bool all_valid = true;

                    for (size_t i = 0; i < devices.size(); ++i) {
                        if (!devices[i].pipeline) {
                            // ダミーデバイスならスキップ
                            frames.push_back(nullptr);
                            continue;
                        }
                        auto fs = devices[i].pipeline->waitForFrames(100);
                        if (!fs) { all_valid = false; break; }
                        frames.push_back(fs);
                    }

                    auto now = std::chrono::steady_clock::now();
                    if (all_valid && std::chrono::duration_cast<std::chrono::milliseconds>(now - last_save).count() >= config.interval_ms) {
                        save_images(frames, current_session_dir, devices);
                        last_save = now;
                    }

                    if (config.mode == CaptureMode::PERIODIC &&
                        std::chrono::duration_cast<std::chrono::seconds>(now - start_time).count() >= config.duration_sec) {
                        std::cout << "指定時間終了\n";
                        capturing = false;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
                std::cout << "セッション終了\n";
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        for (auto& dev : devices) {
            if (dev.pipeline) dev.pipeline->stop();
        }
    }
    
    
    catch (const ob::Error& e) {
        std::cerr << "OBエラー: " << e.getMessage() << std::endl;
        std::cerr << "Enterキーを押して終了してください。" << std::endl;
        std::cin.get();
        return 1;
    }
    catch (const std::exception& e) {
        std::cerr << "例外: " << e.what() << std::endl;
        std::cerr << "Enterキーを押して終了してください。" << std::endl;
        std::cin.get();
        return 1;
    }

    return 0;
}
