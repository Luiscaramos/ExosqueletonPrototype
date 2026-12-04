#pragma once
// ============================================================
// RosMano.h - Envia datos del ESP32 a ROS 2 por WiFi (micro-ROS)
// Uso:  ros.begin() en setup, ros.update() en loop,
//       ros.enviarStructs(lista) o ros.enviar(datos, filas, campos)
// ============================================================
#include <micro_ros_arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <string.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/float32_multi_array.h>
#include "secrets.h"   // WIFI_SSID y WIFI_PASSWORD

// ------------------- CONFIGURACION -------------------
#define ROSMANO_MAX_DATOS 64                 // maximo de numeros por mensaje
static const char* ROSMANO_AGENT_IP   = "10.16.1.4";
static const int   ROSMANO_AGENT_PORT = 8888;
static const char* ROSMANO_NODO       = "esp32_mano";
static const char* ROSMANO_TOPICO     = "esp32/sensores";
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

    // Forma del arreglo: [structs x campos]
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
        if (crear()) { estado_ = CONECTADO; }
        else { destruir(); estado_ = ESPERANDO; }
        break;
      case CONECTADO:
        if (millis() - ultimoPing_ > 1000) {
          ultimoPing_ = millis();
          if (rmw_uros_ping_agent(200, 1) != RMW_RET_OK) estado_ = DESCONECTADO;
        }
        break;
      case DESCONECTADO:
        destruir();
        estado_ = ESPERANDO;
        break;
    }
  }

  bool conectado() const { return estado_ == CONECTADO; }

  // Envia filas x campos numeros (fila = un struct). Regresa true si se publico.
  bool enviar(const float* datos, size_t filas, size_t campos) {
    if (estado_ != CONECTADO) return false;
    size_t n = filas * campos;
    if (n == 0 || n > ROSMANO_MAX_DATOS) return false;
    memcpy(buffer_, datos, n * sizeof(float));
    msg_.data.size = n;
    dims_[0].size = filas;  dims_[0].stride = n;
    dims_[1].size = campos; dims_[1].stride = campos;
    return rcl_publish(&pub_, &msg_, NULL) == RCL_RET_OK;
  }

  // Atajo para un arreglo de structs cuyos campos son TODOS float
  template <typename T, size_t N>
  bool enviarStructs(const T (&lista)[N]) {
    static_assert(sizeof(T) % sizeof(float) == 0,
                  "El struct debe tener solo campos float (usa enviar() si no)");
    return enviar(reinterpret_cast<const float*>(lista), N, sizeof(T) / sizeof(float));
  }

private:
  enum Estado { ESPERANDO, DISPONIBLE, CONECTADO, DESCONECTADO } estado_ = ESPERANDO;
  uint32_t ultimoPing_ = 0;

  rclc_support_t support_;
  rcl_allocator_t allocator_;
  rcl_node_t node_;
  rcl_publisher_t pub_;
  micro_ros_agent_locator locator_;

  std_msgs__msg__Float32MultiArray msg_;
  float buffer_[ROSMANO_MAX_DATOS];
  std_msgs__msg__MultiArrayDimension dims_[2];
  char etiqueta_filas_[7] = "sensor";
  char etiqueta_campos_[6] = "campo";

  static void ponerEtiqueta(std_msgs__msg__MultiArrayDimension& d, char* txt, size_t cap) {
    d.label.data = txt;
    d.label.size = strlen(txt);
    d.label.capacity = cap;
    d.size = 0;
    d.stride = 0;
  }

  bool crear() {
    if (rclc_support_init(&support_, 0, NULL, &allocator_) != RCL_RET_OK) return false;
    if (rclc_node_init_default(&node_, ROSMANO_NODO, "", &support_) != RCL_RET_OK) return false;
    if (rclc_publisher_init_best_effort(&pub_, &node_,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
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
