#pragma once

#include <array>
#include <memory>

#include "esphome/components/sensor/sensor.h"
#include "esphome/components/socket/socket.h"
#include "esphome/core/component.h"
#include "sdm630_protocol.h"

namespace esphome {
namespace sdm630_emulator {

class SDM630Emulator : public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

  void set_port(uint16_t port) { this->port_ = port; }
  void set_unit_id(uint8_t unit_id) { this->unit_id_ = unit_id; }
  void set_max_age(uint32_t ms) { this->max_age_ms_ = ms; }
  void set_nominal_voltage(float v) { this->nominal_voltage_ = v; }
  void set_voltage(uint8_t phase, sensor::Sensor *s) { this->voltage_[phase] = s; }
  void set_power_delivered(uint8_t phase, sensor::Sensor *s) { this->power_delivered_[phase] = s; }
  void set_power_returned(uint8_t phase, sensor::Sensor *s) { this->power_returned_[phase] = s; }

 protected:
  static constexpr uint8_t MAX_CLIENTS = 3;
  static constexpr uint32_t CLIENT_IDLE_TIMEOUT_MS = 60000;

  // Diagnostics: a summary line is logged every STATS_INTERVAL_MS; the thresholds below trigger
  // an immediate warning.
  static constexpr uint32_t STATS_INTERVAL_MS = 60000;
  static constexpr uint32_t REQUEST_GAP_WARN_MS = 3000;  // no request from a connected client
  static constexpr uint32_t LOOP_GAP_WARN_MS = 200;      // main loop did not run

  static constexpr uint8_t TRACE_REQUESTS = 12;  // log the first requests of each connection (DEBUG)

  enum class CloseReason : uint8_t { PEER, ERROR, IDLE, EVICTED, INVALID, SHORT_WRITE };

  struct Client {
    std::unique_ptr<socket::Socket> sock;
    uint8_t buf[MAX_FRAME_LEN];
    size_t len{0};
    uint32_t last_active{0};
    char peer[socket::SOCKADDR_STR_LEN]{};
    uint32_t connected_at{0};
    uint32_t last_request{0};
    uint32_t requests{0};
    // Last request seen on this connection (Modbus transaction id and what it asked for).
    uint16_t last_tid{0};
    uint8_t last_fc{0};
    uint16_t last_addr{0};
    uint16_t last_count{0};
  };

  struct Stats {
    uint32_t accepts{0};
    uint32_t requests{0};
    uint32_t exceptions{0};
    // Transaction id sequence: repeat = same id as the previous request (a retry), skipped = ids that
    // never reached us (request lost, or charger did not send it), jump = non-sequential id.
    uint32_t tid_repeats{0};
    uint32_t tid_skipped{0};
    uint32_t tid_jumps{0};
    uint32_t closed_peer{0};
    uint32_t closed_error{0};
    uint32_t closed_idle{0};
    uint32_t closed_evicted{0};
    uint32_t closed_invalid{0};
    uint32_t closed_short_write{0};
    uint32_t max_request_gap_ms{0};
    uint32_t max_data_gap_ms{0};
    uint32_t max_loop_gap_ms{0};
  };

  void fail_(const char *what);
  void accept_clients_();
  void service_client_(Client &c, uint32_t now);
  void close_client_(Client &c, CloseReason reason);
  void log_stats_(uint32_t now);
  bool collect_values_(Values *out);

  std::unique_ptr<socket::ListenSocket> listen_;
  std::array<Client, MAX_CLIENTS> clients_;

  sensor::Sensor *voltage_[3]{nullptr, nullptr, nullptr};
  sensor::Sensor *power_delivered_[3]{nullptr, nullptr, nullptr};
  sensor::Sensor *power_returned_[3]{nullptr, nullptr, nullptr};

  uint16_t port_{502};
  uint8_t unit_id_{1};
  uint32_t max_age_ms_{10000};
  float nominal_voltage_{230.0f};

  uint32_t last_update_ms_{0};
  bool has_data_{false};
  bool stale_{true};

  Stats stats_;
  uint32_t stats_start_ms_{0};
  uint32_t last_loop_ms_{0};
  uint32_t last_exception_log_ms_{0};
};

}  // namespace sdm630_emulator
}  // namespace esphome
