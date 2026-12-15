/**
 * @file crtp_sitl.h
 * @brief Definizioni binarie CRTP, modelli fisici Crazyflie (params.toml) e
 *        funzioni di conversione sensori/motori adattate da CrazySim
 *        (CrtpUtils.h / crazysim.py) per Webots.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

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

/**
 * @brief Seleziona i parametri fisici dei motori (spinta max e costanti di tempo) per il modello scelto.
 * @param model_name Nome modello CrazySim ("cf2x_T350", "cf2x_L250", "cf2x_P250", "cf21B_500").
 * @return Configurazione con spinta massima in Newton e tau salita/discesa in secondi.
 */
inline MotorModelConfig selectMotorModel(const std::string &model_name) {
  if (model_name == "cf21B_500") return {"cf21B_500", 0.20, 0.0649, 0.0649};
  if (model_name == "cf2x_L250") return {"cf2x_L250", 0.12, 0.1452, 0.1452};
  if (model_name == "cf2x_P250") return {"cf2x_P250", 0.12, 0.1297, 0.1297};
  return {"cf2x_T350", 0.18, 0.088, 0.090};  // Default: Crazyflie 2.1 Thrust-350
}

// Strutture binarie impacchettate senza padding (1:1 con protocollo CRTP CrazySim)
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

/** @brief Converte l'accelerazione da m/s² al formato intero raw BMI088 (LSB). */
inline int16_t accToLsb(double a_ms2) {
  return static_cast<int16_t>(std::clamp(a_ms2 / (kSensorsGPerLsb * kGravity), -32768.0, 32767.0));
}

/** @brief Converte la velocità angolare da rad/s al formato intero raw BMI088 (LSB). */
inline int16_t gyroToLsb(double w_rads) {
  return static_cast<int16_t>(std::clamp(w_rads / (kSensorsDegPerLsb * kDegToRad), -32768.0, 32767.0));
}

/** @brief Calcola la pressione atmosferica simulata in mbar dalla quota Z (modello ISA). */
inline float altToPressureMbar(double alt_m) {
  const double p_pa = kP0Pa * std::pow(1.0 - kLapse * alt_m / kT0K, (kGravity * kMAir) / (kRGas * kLapse));
  return static_cast<float>(p_pa / 100.0);
}

/**
 * @brief Converte il comando PWM del firmware [0..65535] nella velocità target dell'elica [rad/s].
 * @param pwm Valore PWM a 16 bit dal firmware (sotto 7000 = zona morta -> 0 rad/s).
 * @param thrust_max_n Spinta massima del singolo motore in Newton per il modello selezionato.
 */
inline double pwmToOmega(uint16_t pwm, double thrust_max_n) {
  if (pwm < 7000) return 0.0;
  const double thrust_desired = (static_cast<double>(pwm) / 65535.0) * thrust_max_n;
  return std::min(std::sqrt(thrust_desired / kMotorConstant), kMaxOmega);
}
