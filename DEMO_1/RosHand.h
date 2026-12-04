#pragma once
// ============================================================
// RosHand.h - Envia datos del ESP32 a ROS 2 (micro-ROS), por WiFi o cable
// Uso:  ros.begin(transporte) en setup, ros.update() en loop,
//       ros.enviarStructs(cabecera, lista) o ros.enviar(...)
//
// Tiempo: el reloj del ESP32 se sincroniza con el del PC (el del agente)
// al conectar y cada ROSMANO_SYNC_MS. ros.tiempo(us) convierte un instante
// local (esp_timer_get_time) a segundos epoch del PC, el mismo reloj que
// usan MediaPipe, Captury y el rosbag.
// ============================================================
#include <micro_ros_arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <string.h>
#include <math.h>
#include <esp_timer.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/float64_multi_array.h>
#include "secrets.h"   // WIFI_SSID y WIFI_PASSWORD

// ------------------- CONFIGURACION -------------------
#define ROSMANO_MAX_DATOS 64                 // maximo de numeros por mensaje
static const char*    ROSMANO_AGENT_IP   = "10.16.1.4";
static const int      ROSMANO_AGENT_PORT = 8888;
static const char*    ROSMANO_NODO       = "esp32_mano";
static const char*    ROSMANO_TOPICO     = "esp32/sensores";
static const uint32_t ROSMANO_SYNC_MS    = 10000;  // re-sincronizar reloj cada 10 s
static const int      ROSMANO_SYNC_TIMEOUT_MS = 50;
// -----------------------------------------------------

// Transporte: WiFi (UDP al agente) o cable USB (Serial)
enum RosTransport { ROS_WIFI, ROS_SERIAL };

class RosMano {
public:
  // Llamar una vez en setup().
  // OJO: con ROS_SERIAL micro-ROS usa el puerto Serial; no imprimir nada en Serial.
  void begin(RosTransport transporte = ROS_WIFI) {
    allocator_ = rcl_get_default_allocator();

    // Memoria fija del mensaje (micro-ROS no la reserva solo)
    msg_.data.data = buffer_;
    msg_.data.size = 0;
    msg_.data.capacity = ROSMANO_MAX_DATOS;

    // Forma del arreglo: [cabecera] + [filas x campos]
    ponerEtiqueta(dims_[0], etiqueta_filas_, sizeof(etiqueta_filas_));
    ponerEtiqueta(dims_[1], etiqueta_campos_, sizeof(etiqueta_campos_));
    msg_.layout.dim.data = dims_;
    msg_.layout.dim.size = 2;
    msg_.layout.dim.capacity = 2;
    msg_.layout.data_offset = 0;

    if (transporte == ROS_SERIAL) {
      // Cable: micro-ROS por el USB/Serial (115200 baudios)
      set_microros_transports();
      estado_ = ESPERANDO;
      return;
    }

    // WiFi: el ESP32 crea su propia red
    locator_.address.fromString(ROSMANO_AGENT_IP);
    locator_.port = ROSMANO_AGENT_PORT;
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);
    delay(1000);
    WiFi.softAPConfig(IPAddress(10, 16, 1, 1), IPAddress(10, 16, 1, 1),
                      IPAddress(255, 255, 255, 0));

    rmw_uros_set_custom_transport(false, (void*)&locator_,
      arduino_wifi_transport_open, arduino_wifi_transport_close,
      arduino_wifi_transport_write, arduino_wifi_transport_read);

    estado_ = ESPERANDO;
  }

  // Llamar en cada vuelta de loop() (no bloquea mientras hay conexion)
  void update() {
    switch (estado_) {
      case ESPERANDO:
        if (millis() - ultimoPing_ > 1000) {
          ultimoPing_ = millis();
          if (rmw_uros_ping_agent(50, 1) == RMW_RET_OK) estado_ = DISPONIBLE;
        }
        break;
      case DISPONIBLE:
        if (crear()) { estado_ = CONECTADO; sincronizar(); }
        else { destruir(); estado_ = ESPERANDO; }
        break;
      case CONECTADO:
        if (millis() - ultimoPing_ > 1000) {
          ultimoPing_ = millis();
          if (rmw_uros_ping_agent(200, 1) != RMW_RET_OK) { estado_ = DESCONECTADO; break; }
        }
        if (millis() - ultimoSync_ > ROSMANO_SYNC_MS) sincronizar();
        break;
      case DESCONECTADO:
        destruir();
        estado_ = ESPERANDO;
        break;
    }
  }

  bool conectado()    const { return estado_ == CONECTADO; }
  bool sincronizado() const { return sincronizado_; }

  // Instante local (us de esp_timer_get_time) -> segundos epoch del PC.
  // NAN si el reloj aun no se sincroniza o si local_us == 0 (nunca hubo dato).
  double tiempo(int64_t local_us) const {
    if (!sincronizado_ || local_us == 0) return NAN;
    return (double)(local_us + offsetUs_) * 1e-6;
  }

  // Publica: [cabecera (nCab numeros)] + [filas x campos numeros].
  // La cabecera va antes de la matriz (layout.data_offset = nCab).
  bool enviar(const double* cabecera, size_t nCab,
              const double* datos, size_t filas, size_t campos) {
    if (estado_ != CONECTADO) return false;
    size_t n = filas * campos;
    if (n == 0 || nCab + n > ROSMANO_MAX_DATOS) return false;
    if (nCab) memcpy(buffer_, cabecera, nCab * sizeof(double));
    memcpy(buffer_ + nCab, datos, n * sizeof(double));
    msg_.data.size = nCab + n;
    msg_.layout.data_offset = nCab;
    dims_[0].size = filas;  dims_[0].stride = n;
    dims_[1].size = campos; dims_[1].stride = campos;
    return rcl_publish(&pub_, &msg_, NULL) == RCL_RET_OK;
  }

  // Atajo para cabecera + arreglo de structs cuyos campos son TODOS double
  template <size_t H, typename T, size_t N>
  bool enviarStructs(const double (&cabecera)[H], const T (&lista)[N]) {
    static_assert(sizeof(T) % sizeof(double) == 0,
                  "El struct debe tener solo campos double (usa enviar() si no)");
    return enviar(cabecera, H, reinterpret_cast<const double*>(lista),
                  N, sizeof(T) / sizeof(double));
  }

private:
  enum Estado { ESPERANDO, DISPONIBLE, CONECTADO, DESCONECTADO } estado_ = ESPERANDO;
  uint32_t ultimoPing_ = 0;
  uint32_t ultimoSync_ = 0;
  bool     sincronizado_ = false;
  int64_t  offsetUs_ = 0;     // epoch_PC_us = esp_timer_us + offsetUs_

  rclc_support_t support_;
  rcl_allocator_t allocator_;
  rcl_node_t node_;
  rcl_publisher_t pub_;
  micro_ros_agent_locator locator_;

  std_msgs__msg__Float64MultiArray msg_;
  double buffer_[ROSMANO_MAX_DATOS];
  std_msgs__msg__MultiArrayDimension dims_[2];
  char etiqueta_filas_[6]  = "dedo";
  char etiqueta_campos_[6] = "campo";

  static void ponerEtiqueta(std_msgs__msg__MultiArrayDimension& d, char* txt, size_t cap) {
    d.label.data = txt;
    d.label.size = strlen(txt);
    d.label.capacity = cap;
    d.size = 0;
    d.stride = 0;
  }

  // Pide la hora al agente (PC) y guarda la diferencia con el reloj local.
  // Si falla se conserva el offset anterior (el reloj del ESP32 deriva poco).
  void sincronizar() {
    ultimoSync_ = millis();
    if (rmw_uros_sync_session(ROSMANO_SYNC_TIMEOUT_MS) != RMW_RET_OK) return;
    if (!rmw_uros_epoch_synchronized()) return;
    int64_t local_us = esp_timer_get_time();
    int64_t epoch_us = rmw_uros_epoch_nanos() / 1000;
    offsetUs_ = epoch_us - local_us;
    sincronizado_ = true;
  }

  bool crear() {
    if (rclc_support_init(&support_, 0, NULL, &allocator_) != RCL_RET_OK) return false;
    if (rclc_node_init_default(&node_, ROSMANO_NODO, "", &support_) != RCL_RET_OK) return false;
    if (rclc_publisher_init_best_effort(&pub_, &node_,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray),
          ROSMANO_TOPICO) != RCL_RET_OK) return false;
    return true;
  }

  void destruir() {
    rmw_context_t* ctx = rcl_context_get_rmw_context(&support_.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
    rcl_publisher_fini(&pub_, &node_);
    rcl_node_fini(&node_);
    rclc_support_fini(&support_);
  }
};
