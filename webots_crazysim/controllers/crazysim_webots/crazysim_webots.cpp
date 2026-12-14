/**
 * @file crazysim_webots.cpp
 * @brief Controller C++ nativo Webots che collega il vero firmware Bitcraze SITL (cf2)
 *        e Crazyswarm2 (cflib) via UDP, usando lo stesso identico protocollo CRTP
 *        di CrazySim (crazysim_plugin.cpp / crazysim.py).
 *
 * Argomenti da Webots (`controllerArgs`):
 *   argv[1] = agent_id (0, 1, 2, 3...) -> porte 19950+id (cf2) e 19850+id (cflib)
 *   argv[2] = model_type ("cf2x_T350" default, "cf2x_L250", "cf2x_P250", "cf21B_500")
 */

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#include <webots/accelerometer.h>
#include <webots/gps.h>
#include <webots/gyro.h>
#include <webots/inertial_unit.h>
#include <webots/motor.h>
#include <webots/robot.h>

namespace {

// Costanti protocollo CRTP CrazySim (identiche a CrtpUtils.h e crazysim.py)
constexpr uint8_t kCrtpHdrSim = (0x09 << 4) | 0;             // 0x90 (SIM port, ch 0)
constexpr uint8_t kCrtpHdrLoc = (0x06 << 4) | (1 << 2) | 1;  // 0x65 (LOC port, ch 1)
constexpr uint8_t kSensorGyroAcc = 0;
constexpr uint8_t kSensorBaro = 2;
constexpr uint8_t kGenLocExtPose = 0x08;

// Fattori di scala BMI088 del firmware Bitcraze SITL (sensors_sitl.c) e atmosfera standard
constexpr double kGravity = 9.81;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kSensorsGPerLsb = (2.0 * 16.0) / 65536.0;
constexpr double kSensorsDegPerLsb = (2.0 * 2000.0) / 65536.0;
constexpr double kMotorConstant = 4.0e-5;
constexpr double kMaxOmega = 600.0;
constexpr double kT0K = 288.15, kP0Pa = 101325.0, kLapse = 0.0065, kRGas = 8.314, kMAir = 0.0289644;

struct MotorModelConfig {
  const char *name;
  double thrust_max_n, tau_up, tau_down;
};

MotorModelConfig selectMotorModel(const std::string &model_name) {
  if (model_name == "cf21B_500") return {"cf21B_500", 0.20, 0.0649, 0.0649};
  if (model_name == "cf2x_L250") return {"cf2x_L250", 0.12, 0.1452, 0.1452};
  if (model_name == "cf2x_P250") return {"cf2x_P250", 0.12, 0.1297, 0.1297};
  return {"cf2x_T350", 0.18, 0.088, 0.090};  // Default: Crazyflie 2.1 Thrust-350
}

#pragma pack(push, 1)
struct ImuPacket { uint8_t header, type; int16_t ax, ay, az, gx, gy, gz; };
struct BaroPacket { uint8_t header, type; float pressure_mbar, temperature_c, asl_m; };
struct ExtPosePacket { uint8_t header, id; float x, y, z, qx, qy, qz, qw; };
struct MotorPacket { uint8_t header; uint16_t m[4]; };
#pragma pack(pop)

static_assert(sizeof(ImuPacket) == 14, "ImuPacket deve essere 14 byte");
static_assert(sizeof(BaroPacket) == 14, "BaroPacket deve essere 14 byte");
static_assert(sizeof(ExtPosePacket) == 30, "ExtPosePacket deve essere 30 byte");
static_assert(sizeof(MotorPacket) == 9, "MotorPacket deve essere 9 byte");

int16_t accToLsb(double a_ms2) {
  return static_cast<int16_t>(std::clamp(a_ms2 / (kSensorsGPerLsb * kGravity), -32768.0, 32767.0));
}

int16_t gyroToLsb(double w_rads) {
  return static_cast<int16_t>(std::clamp(w_rads / (kSensorsDegPerLsb * kDegToRad), -32768.0, 32767.0));
}

float altToPressureMbar(double alt_m) {
  const double p_pa = kP0Pa * std::pow(1.0 - kLapse * alt_m / kT0K, (kGravity * kMAir) / (kRGas * kLapse));
  return static_cast<float>(p_pa / 100.0);
}

// Conversione PWM [0..65535] -> omega [rad/s] (identica a PWM2OMEGA in CrtpUtils.h)
double pwmToOmega(uint16_t pwm, double thrust_max_n) {
  if (pwm < 7000) return 0.0;
  const double thrust_desired = (static_cast<double>(pwm) / 65535.0) * thrust_max_n;
  return std::min(std::sqrt(thrust_desired / kMotorConstant), kMaxOmega);
}

int bindUdpSocket(int port) {
  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) {
    std::cerr << "[crazysim_webots] Errore apertura socket UDP sulla porta " << port << std::endl;
    return -1;
  }

  int reuse = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

  // Timeout 200ms per consentire l'uscita pulita dei thread alla chiusura di Webots
  struct timeval tv{0, 200000};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

  struct sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(static_cast<uint16_t>(port));

  if (bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
    std::cerr << "[crazysim_webots] Errore bind UDP sulla porta " << port << std::endl;
    close(fd);
    return -1;
  }
  return fd;
}

// Stato condiviso del ponte UDP (un processo Webots controller = un singolo drone)
int g_agent_id = 0;
double g_thrust_max_n = 0.18;
int g_fw_sock = -1, g_cflib_sock = -1;
std::atomic<bool> g_running{false}, g_fw_connected{false};
std::mutex g_fw_mutex, g_cflib_mutex, g_motor_mutex;
struct sockaddr_in g_fw_addr{}, g_cflib_addr{};
socklen_t g_fw_addr_len = 0, g_cflib_addr_len = 0;
bool g_cflib_connected = false;
double g_omega_ref[4] = {0.0, 0.0, 0.0, 0.0};

void sendToFirmware(const void *data, size_t len) {
  if (!g_fw_connected.load()) return;
  std::lock_guard<std::mutex> lock(g_fw_mutex);
  sendto(g_fw_sock, data, len, 0, reinterpret_cast<const struct sockaddr *>(&g_fw_addr), g_fw_addr_len);
}

void sendToCflib(const void *data, size_t len) {
  std::lock_guard<std::mutex> lock(g_cflib_mutex);
  if (!g_cflib_connected) return;
  sendto(g_cflib_sock, data, len, 0, reinterpret_cast<const struct sockaddr *>(&g_cflib_addr), g_cflib_addr_len);
}

// Thread 1: riceve motori PWM (o pacchetti per cflib) dal firmware cf2
void recvFirmwareLoop() {
  uint8_t buf[64];
  while (g_running.load()) {
    struct sockaddr_in src{};
    socklen_t src_len = sizeof(src);
    const ssize_t n = recvfrom(g_fw_sock, buf, sizeof(buf), 0, reinterpret_cast<struct sockaddr *>(&src), &src_len);
    if (n <= 0) continue;

    // Handshake iniziale 0xF3 dal firmware SITL
    if (n == 1 && buf[0] == 0xF3) {
      {
        std::lock_guard<std::mutex> lock(g_fw_mutex);
        g_fw_addr = src;
        g_fw_addr_len = src_len;
        g_fw_connected = true;
        const uint8_t ack = 0xF3;
        sendto(g_fw_sock, &ack, 1, 0, reinterpret_cast<const struct sockaddr *>(&g_fw_addr), g_fw_addr_len);
      }
      std::cout << "[crazysim_webots] Agent " << g_agent_id << ": firmware cf2 connesso (0xF3 OK)" << std::endl;
      continue;
    }

    // Pacchetto motori PWM dal firmware (header 0x90, 9 byte)
    if (buf[0] == kCrtpHdrSim && n >= static_cast<ssize_t>(sizeof(MotorPacket))) {
      MotorPacket mp{};
      std::memcpy(&mp, buf, sizeof(MotorPacket));
      std::lock_guard<std::mutex> lock(g_motor_mutex);
      for (int i = 0; i < 4; ++i) g_omega_ref[i] = pwmToOmega(mp.m[i], g_thrust_max_n);
      continue;
    }

    // Ignora pacchetti SIM interni (0x91 LED, 0x92...), inoltra il resto a cflib
    if ((buf[0] & 0xF0) == (0x09 << 4)) continue;
    sendToCflib(buf, static_cast<size_t>(n));
  }
}

// Thread 2: riceve comandi CRTP da Crazyswarm2 (cflib) e li inoltra al firmware cf2
void recvCflibLoop() {
  uint8_t buf[64];
  while (g_running.load()) {
    struct sockaddr_in src{};
    socklen_t src_len = sizeof(src);
    const ssize_t n = recvfrom(g_cflib_sock, buf, sizeof(buf), 0, reinterpret_cast<struct sockaddr *>(&src), &src_len);
    if (n <= 0) continue;

    {
      std::lock_guard<std::mutex> lock(g_cflib_mutex);
      g_cflib_addr = src;
      g_cflib_addr_len = src_len;
      g_cflib_connected = true;
    }

    // Echo pacchetto nullo 0xFF richiesto da cflib per scan/ping
    if (n == 1 && buf[0] == 0xFF) sendToCflib(buf, 1);
    sendToFirmware(buf, static_cast<size_t>(n));
  }
}

}  // namespace

int main(int argc, char **argv) {
  wb_robot_init();

  g_agent_id = (argc > 1) ? std::atoi(argv[1]) : 0;
  const MotorModelConfig model = selectMotorModel((argc > 2) ? argv[2] : "cf2x_T350");
  g_thrust_max_n = model.thrust_max_n;
  const int timestep = static_cast<int>(wb_robot_get_basic_time_step());
  const double dt = timestep / 1000.0;

  // 1. Inizializza i 4 motori Webots e i 4 sensori
  WbDeviceTag motors[4] = {
      wb_robot_get_device("m1_motor"), wb_robot_get_device("m2_motor"),
      wb_robot_get_device("m3_motor"), wb_robot_get_device("m4_motor"),
  };
  for (int i = 0; i < 4; ++i) {
    wb_motor_set_position(motors[i], INFINITY);
    wb_motor_set_acceleration(motors[i], -1.0);
    wb_motor_set_available_torque(motors[i], 10000.0);
    wb_motor_set_velocity(motors[i], 0.0);
  }

  WbDeviceTag acc = wb_robot_get_device("accelerometer");
  WbDeviceTag gyro = wb_robot_get_device("gyro");
  WbDeviceTag gps = wb_robot_get_device("gps");
  WbDeviceTag imu = wb_robot_get_device("inertial_unit");
  wb_accelerometer_enable(acc, timestep);
  wb_gyro_enable(gyro, timestep);
  wb_gps_enable(gps, timestep);
  wb_inertial_unit_enable(imu, timestep);

  // 2. Avvia socket UDP e thread di ricezione asincroni
  const int fw_port = 19950 + g_agent_id;
  const int cflib_port = 19850 + g_agent_id;
  g_fw_sock = bindUdpSocket(fw_port);
  g_cflib_sock = bindUdpSocket(cflib_port);
  if (g_fw_sock < 0 || g_cflib_sock < 0) {
    wb_robot_cleanup();
    return 1;
  }
  std::cout << "[crazysim_webots] Agent " << g_agent_id << " (" << model.name
            << ") in ascolto: fw=" << fw_port << " cflib=" << cflib_port << std::endl;

  g_running = true;
  std::thread fw_thread(recvFirmwareLoop);
  std::thread cflib_thread(recvCflibLoop);

  // Direzione fisica eliche Crazyflie 2.1: m1,m3 CCW (+1), m2,m4 CW (-1)
  const double motor_sign[4] = {1.0, -1.0, 1.0, -1.0};
  double omega_curr[4] = {0.0, 0.0, 0.0, 0.0};
  double pose_acc = 0.0, baro_acc = 0.0;

  // 3. Ciclo fisico principale sincronizzato con Webots
  while (wb_robot_step(timestep) != -1) {
    double omega_ref[4];
    {
      std::lock_guard<std::mutex> lock(g_motor_mutex);
      std::memcpy(omega_ref, g_omega_ref, sizeof(omega_ref));
    }
    for (int i = 0; i < 4; ++i) {
      const double tau = (omega_ref[i] >= omega_curr[i]) ? model.tau_up : model.tau_down;
      omega_curr[i] = std::clamp(omega_curr[i] + (omega_ref[i] - omega_curr[i]) * (dt / tau), 0.0, kMaxOmega);
      wb_motor_set_velocity(motors[i], motor_sign[i] * omega_curr[i]);
    }

    if (!g_fw_connected.load()) continue;

    const double *acc_vals = wb_accelerometer_get_values(acc);
    const double *gyro_vals = wb_gyro_get_values(gyro);
    const double *gps_vals = wb_gps_get_values(gps);
    const double *quat_vals = wb_inertial_unit_get_quaternion(imu);
    if (!std::isfinite(acc_vals[0]) || !std::isfinite(gyro_vals[0]) ||
        !std::isfinite(gps_vals[0]) || !std::isfinite(quat_vals[0])) {
      continue;
    }

    // IMU ad ogni step (250 Hz con basicTimeStep=4)
    ImuPacket imu_pkt{kCrtpHdrSim, kSensorGyroAcc,
                      accToLsb(acc_vals[0]), accToLsb(acc_vals[1]), accToLsb(acc_vals[2]),
                      gyroToLsb(gyro_vals[0]), gyroToLsb(gyro_vals[1]), gyroToLsb(gyro_vals[2])};
    sendToFirmware(&imu_pkt, sizeof(imu_pkt));

    // Posa esterna (OptiTrack virtuale) a 100 Hz
    pose_acc += dt;
    if (pose_acc >= 0.01) {
      pose_acc -= 0.01;
      ExtPosePacket pose_pkt{kCrtpHdrLoc, kGenLocExtPose,
                             static_cast<float>(gps_vals[0]), static_cast<float>(gps_vals[1]),
                             static_cast<float>(gps_vals[2]), static_cast<float>(quat_vals[0]),
                             static_cast<float>(quat_vals[1]), static_cast<float>(quat_vals[2]),
                             static_cast<float>(quat_vals[3])};
      sendToFirmware(&pose_pkt, sizeof(pose_pkt));
    }

    // Barometro a 50 Hz
    baro_acc += dt;
    if (baro_acc >= 0.02) {
      baro_acc -= 0.02;
      BaroPacket baro_pkt{kCrtpHdrSim, kSensorBaro, altToPressureMbar(gps_vals[2]), 25.0f, static_cast<float>(gps_vals[2])};
      sendToFirmware(&baro_pkt, sizeof(baro_pkt));
    }
  }

  g_running = false;
  if (fw_thread.joinable()) fw_thread.join();
  if (cflib_thread.joinable()) cflib_thread.join();
  close(g_fw_sock);
  close(g_cflib_sock);
  wb_robot_cleanup();
  return 0;
}
