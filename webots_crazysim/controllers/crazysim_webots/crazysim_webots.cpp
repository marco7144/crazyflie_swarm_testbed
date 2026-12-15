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

#include "crtp_sitl.h"

namespace {

/**
 * @brief Apre e mette in ascolto una socket UDP IPv4 locale.
 *
 * Imposta SO_REUSEADDR (riavvio rapido senza attese OS) e un timeout
 * SO_RCVTIMEO di 200 ms così i thread possono terminare in modo pulito
 * quando Webots chiude la simulazione.
 *
 * @param port Porta UDP locale (19950+id per cf2, 19850+id per cflib).
 * @return File descriptor della socket (>= 0), oppure -1 in caso di errore.
 */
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

/**
 * @brief Stato condiviso del ponte UDP (un processo controller = un singolo drone).
 *
 * Protezione concorrenza tra Main Thread, recvFirmwareLoop e recvCflibLoop:
 * - g_running / g_fw_connected : flag atomici letti/scritti senza lock.
 * - g_fw_mutex                 : protegge g_fw_addr e sendto() su g_fw_sock.
 * - g_cflib_mutex              : protegge g_cflib_connected, g_cflib_addr e sendto() su g_cflib_sock.
 * - g_motor_mutex              : protegge i target motori g_omega_ref[4].
 */
int g_agent_id = 0;
double g_thrust_max_n = 0.18;
int g_fw_sock = -1, g_cflib_sock = -1;
std::atomic<bool> g_running{false}, g_fw_connected{false};
std::mutex g_fw_mutex, g_cflib_mutex, g_motor_mutex;
struct sockaddr_in g_fw_addr{}, g_cflib_addr{};
socklen_t g_fw_addr_len = 0, g_cflib_addr_len = 0;
bool g_cflib_connected = false;
double g_omega_ref[4] = {0.0, 0.0, 0.0, 0.0};

/**
 * @brief Invia un pacchetto grezzo al firmware SITL ./cf2 (thread-safe).
 * @param data Puntatore ai byte da inviare (es. ImuPacket, BaroPacket, ExtPosePacket o relay CRTP).
 * @param len  Lunghezza in byte del pacchetto.
 */
void sendToFirmware(const void *data, size_t len) {
  if (!g_fw_connected.load()) return;
  std::lock_guard<std::mutex> lock(g_fw_mutex);
  sendto(g_fw_sock, data, len, 0, reinterpret_cast<const struct sockaddr *>(&g_fw_addr), g_fw_addr_len);
}

/**
 * @brief Invia un pacchetto grezzo verso Crazyswarm2 / cflib (thread-safe).
 * @param data Puntatore ai byte CRTP ricevuti dal firmware (log, param, ack).
 * @param len  Lunghezza in byte del pacchetto.
 */
void sendToCflib(const void *data, size_t len) {
  std::lock_guard<std::mutex> lock(g_cflib_mutex);
  if (!g_cflib_connected) return;
  sendto(g_cflib_sock, data, len, 0, reinterpret_cast<const struct sockaddr *>(&g_cflib_addr), g_cflib_addr_len);
}

/**
 * @brief Thread 1: riceve e smista i pacchetti provenienti dal firmware SITL ./cf2 (porta 19950+id).
 *
 * Gestisce tre casi in ordine:
 * - Handshake iniziale 0xF3 (1 byte): salva l'indirizzo di ./cf2, risponde ACK 0xF3 e sblocca l'invio sensori.
 * - Pacchetto motori PWM (0x90, 9 byte): converte i 4 PWM in velocità angolari e aggiorna g_omega_ref.
 * - Altri pacchetti SIM interni (porta CRTP 0x09) ignorati; tutto il resto viene inoltrato a cflib.
 */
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

/**
 * @brief Thread 2: riceve i comandi CRTP da Crazyswarm2 / cflib (porta 19850+id) e li inoltra a ./cf2.
 *
 * Memorizza l'indirizzo sorgente di cflib, risponde con l'eco 0xFF richiesto
 * da cflib per rilevare il link attivo, e gira ogni comando verso il firmware.
 */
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

/**
 * @brief Entry point del controller Webots: collega hardware simulato, thread UDP e ciclo fisico.
 *
 * Fasi di esecuzione:
 * 1. Inizializza i 4 motori e i 4 sensori Webots (acc, gyro, gps, inertial_unit).
 * 2. Apre le due socket UDP (19950+id e 19850+id) e avvia i thread di ricezione.
 * 3. Ad ogni step di Webots aggiorna la velocità delle eliche (filtro 1° ordine) e invia IMU/Posa/Baro a ./cf2.
 *
 * @param argc Numero di argomenti passati da `controllerArgs`.
 * @param argv `argv[1]` = agent_id (default 0), `argv[2]` = modello (default "cf2x_T350").
 * @return 0 su uscita pulita, 1 se fallisce l'apertura delle socket UDP.
 */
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
