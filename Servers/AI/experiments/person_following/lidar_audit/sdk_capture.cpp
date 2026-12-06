// Raw RPLIDAR capture through the official SLLIDAR SDK (no ROS). Read-only measurement tool.
//
// Opens the serial port exactly as sllidar_ros2 does (connect, device info, health, setMotorSpeed(),
// startScanExpress in the named mode) and writes every revolution returned by grabScanDataHq without
// any filtering: angle_z_q14, dist_mm_q2 (0 = no valid measurement), quality and flag of every sample,
// in acquisition order. The serial port must not be in use by another process (sllidar_node stopped).
//
// usage: sdk_capture PORT BAUD OUT_PREFIX MODE:SECONDS [MODE:SECONDS ...]
// output: OUT_PREFIX-<MODE>.bin, records: "REV1" u64 wall_ns  i64 grab_ns  u32 count  count x
//         (u16 angle_z_q14, u32 dist_mm_q2, u8 quality, u8 flag), little endian, packed.
//         OUT_PREFIX-info.txt: device info, health and all supported scan modes.
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "sl_lidar.h"
#include "sl_lidar_driver.h"

using namespace sl;

static volatile sig_atomic_t stop_requested = 0;
static void on_signal(int) { stop_requested = 1; }

static long long wall_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}

int main(int argc, char** argv) {
    if (argc < 5) {
        std::fprintf(stderr, "usage: %s PORT BAUD OUT_PREFIX MODE:SECONDS [...]\n", argv[0]);
        return 2;
    }
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    const std::string port = argv[1], prefix = argv[3];
    const int baud = std::atoi(argv[2]);

    ILidarDriver* drv = *createLidarDriver();
    IChannel* channel = *createSerialPortChannel(port, baud);
    if (SL_IS_FAIL(drv->connect(channel))) {
        std::fprintf(stderr, "cannot connect to %s\n", port.c_str());
        delete drv;
        return 1;
    }
    FILE* info = std::fopen((prefix + "-info.txt").c_str(), "w");
    sl_lidar_response_device_info_t dev;
    if (SL_IS_OK(drv->getDeviceInfo(dev))) {
        std::fprintf(info, "model %u firmware %u.%02u hardware %u serial ", dev.model, dev.firmware_version >> 8,
                     dev.firmware_version & 0xFF, dev.hardware_version);
        for (int i = 0; i < 16; ++i) std::fprintf(info, "%02X", dev.serialnum[i]);
        std::fprintf(info, "\n");
    }
    sl_lidar_response_device_health_t health;
    if (SL_IS_OK(drv->getHealth(health)))
        std::fprintf(info, "health status %u error_code %u\n", health.status, health.error_code);
    std::vector<LidarScanMode> modes;
    drv->getAllSupportedScanModes(modes);
    for (auto& m : modes)
        std::fprintf(info, "mode id %u name %s us_per_sample %.3f max_distance %.1f ans_type %u\n", m.id, m.scan_mode,
                     m.us_per_sample, m.max_distance, m.ans_type);
    std::fflush(info);

    int status = 0;
    drv->setMotorSpeed();
    for (int a = 4; a < argc && !stop_requested; ++a) {
        std::string spec = argv[a];
        size_t colon = spec.find(':');
        std::string name = spec.substr(0, colon);
        double seconds = std::atof(spec.substr(colon + 1).c_str());
        sl_u16 id = sl_u16(-1);
        for (auto& m : modes) if (name == m.scan_mode) id = m.id;
        if (id == sl_u16(-1)) {
            std::fprintf(info, "mode %s not supported\n", name.c_str());
            status = 1;
            continue;
        }
        LidarScanMode used;
        if (SL_IS_FAIL(drv->startScanExpress(false, id, 0, &used))) {
            std::fprintf(info, "start %s failed\n", name.c_str());
            status = 1;
            continue;
        }
        std::fprintf(info, "started %s us_per_sample %.3f max_distance %.1f at %lld\n", used.scan_mode,
                     used.us_per_sample, used.max_distance, wall_ns());
        FILE* out = std::fopen((prefix + "-" + name + ".bin").c_str(), "wb");
        std::vector<sl_lidar_response_measurement_node_hq_t> nodes(8192);
        long long end = wall_ns() + (long long)(seconds * 1e9);
        unsigned revs = 0, fails = 0;
        while (!stop_requested && wall_ns() < end) {
            size_t count = nodes.size();
            long long t0 = wall_ns();
            sl_result r = drv->grabScanDataHq(nodes.data(), count);
            long long t1 = wall_ns();
            if (SL_IS_FAIL(r)) { ++fails; continue; }
            unsigned c = (unsigned)count;
            long long grab = t1 - t0;
            std::fwrite("REV1", 1, 4, out);
            std::fwrite(&t1, 8, 1, out);
            std::fwrite(&grab, 8, 1, out);
            std::fwrite(&c, 4, 1, out);
            for (size_t i = 0; i < count; ++i) {
                std::fwrite(&nodes[i].angle_z_q14, 2, 1, out);
                std::fwrite(&nodes[i].dist_mm_q2, 4, 1, out);
                std::fwrite(&nodes[i].quality, 1, 1, out);
                std::fwrite(&nodes[i].flag, 1, 1, out);
            }
            ++revs;
        }
        std::fclose(out);
        std::fprintf(info, "stopped %s revolutions %u grab_failures %u at %lld\n", name.c_str(), revs, fails, wall_ns());
        std::fflush(info);
        drv->stop();
    }
    drv->setMotorSpeed(0);
    drv->disconnect();
    std::fclose(info);
    delete drv;
    return status;
}
