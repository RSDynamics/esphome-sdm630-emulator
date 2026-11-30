#include "sdm630_emulator.h"

#include <cerrno>
#include <cinttypes>
#include <cstdio>
#include <cstring>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome {
namespace sdm630_emulator {

static const char *const TAG = "sdm630_emulator";

void SDM630Emulator::fail_(const char *what) {
  ESP_LOGE(TAG, "Socket %s failed: errno %d", what, errno);
  this->listen_.reset();
  this->mark_failed();
}

void SDM630Emulator::setup() {
  // Freshness is tracked on the L1 import sensor: the DSMR component republishes it with every
  // telegram (about once per second), even if the value did not change.
  this->power_delivered_[0]->add_on_state_callback([this](float) {
    uint32_t t = millis();
    if (this->has_data_) {
      uint32_t gap = t - this->last_update_ms_;
      if (gap > this->stats_.max_data_gap_ms) this->stats_.max_data_gap_ms = gap;
    }
    this->last_update_ms_ = t;
    this->has_data_ = true;
  });
  this->stats_start_ms_ = millis();

  this->listen_ = socket::socket_ip_loop_monitored(SOCK_STREAM, 0);
  if (this->listen_ == nullptr) {
    this->fail_("creation");
    return;
  }
  int enable = 1;
  this->listen_->setsockopt(SOL_SOCKET, SO_REUSEADDR, &enable, sizeof(int));
  if (this->listen_->setblocking(false) != 0) {
    this->fail_("nonblocking");
    return;
  }
  struct sockaddr_storage server;
  socklen_t sl = socket::set_sockaddr_any((struct sockaddr *) &server, sizeof(server), this->port_);
  if (sl == 0) {
    this->fail_("set sockaddr");
    return;
  }
  if (this->listen_->bind((struct sockaddr *) &server, sl) != 0) {
    this->fail_("bind");
    return;
  }
  if (this->listen_->listen(MAX_CLIENTS) != 0) {
    this->fail_("listen");
    return;
  }
}

void SDM630Emulator::dump_config() {
  ESP_LOGCONFIG(TAG,
                "SDM630 Modbus TCP emulator:\n"
                "  Port: %u\n"
                "  Unit ID: %u\n"
                "  Max data age: %" PRIu32 " ms\n"
                "  Nominal voltage: %.0f V\n"
                "  Diagnostics (DEBUG): summary every %" PRIu32 " s, first %u requests of each connection traced\n"
                "  Diagnostics (WARN): request gap > %" PRIu32 " ms, loop gap > %" PRIu32 " ms",
                this->port_, this->unit_id_, this->max_age_ms_, this->nominal_voltage_, STATS_INTERVAL_MS / 1000,
                static_cast<unsigned>(TRACE_REQUESTS), REQUEST_GAP_WARN_MS, LOOP_GAP_WARN_MS);
}

bool SDM630Emulator::collect_values_(Values *out) {
  bool fresh = this->has_data_ && (millis() - this->last_update_ms_) <= this->max_age_ms_;
  if (fresh != !this->stale_) {
    this->stale_ = !fresh;
    if (this->stale_) {
      ESP_LOGW(TAG, "No fresh meter data for %" PRIu32 " ms: answering Modbus reads with an error", this->max_age_ms_);
    } else {
      ESP_LOGI(TAG, "Meter data is fresh again");
    }
  }
  if (!fresh) return false;

  float volt[3], delivered[3], returned[3];
  for (int i = 0; i < 3; i++) {
    volt[i] = this->voltage_[i] != nullptr ? this->voltage_[i]->state : NAN;
    delivered[i] = this->power_delivered_[i] != nullptr ? this->power_delivered_[i]->state : NAN;
    returned[i] = this->power_returned_[i] != nullptr ? this->power_returned_[i]->state : NAN;
  }
  // L1 import is the freshness sensor: if it has no value, do not pretend to have data.
  // Phases whose import sensor has no value (L2/L3 on a single-phase connection) read all zero.
  if (std::isnan(delivered[0])) return false;
  *out = compute_values(volt, delivered, returned, this->nominal_voltage_);
  return true;
}

void SDM630Emulator::close_client_(Client &c, CloseReason reason) {
  if (c.sock != nullptr) {
    const char *why = "";
    bool unexpected = true;
    switch (reason) {
      case CloseReason::PEER: why = "closed by peer"; this->stats_.closed_peer++; unexpected = false; break;
      case CloseReason::ERROR: why = "socket error"; this->stats_.closed_error++; break;
      case CloseReason::IDLE: why = "idle timeout"; this->stats_.closed_idle++; unexpected = false; break;
      case CloseReason::EVICTED: why = "evicted for a new client"; this->stats_.closed_evicted++; break;
      case CloseReason::INVALID: why = "invalid frame"; this->stats_.closed_invalid++; break;
      case CloseReason::SHORT_WRITE: why = "short write"; this->stats_.closed_short_write++; break;
    }
    uint32_t t = millis();
    // "silent" = time since we last received anything: a reset right after a normal request means the
    // charger hung up by itself; a long silence first means it gave up waiting.
    if (unexpected) {
      ESP_LOGW(TAG,
               "Closing %s: %s (connected %" PRIu32 " ms, %" PRIu32 " requests, silent for %" PRIu32
               " ms, last tid=%u fc=%u addr=%u)",
               c.peer, why, t - c.connected_at, c.requests, t - c.last_active, c.last_tid, c.last_fc, c.last_addr);
    } else {
      ESP_LOGD(TAG,
               "Closing %s: %s (connected %" PRIu32 " ms, %" PRIu32 " requests, silent for %" PRIu32
               " ms, last tid=%u fc=%u addr=%u)",
               c.peer, why, t - c.connected_at, c.requests, t - c.last_active, c.last_tid, c.last_fc, c.last_addr);
    }
    c.sock->close();
    c.sock.reset();
  }
  c.len = 0;
}

void SDM630Emulator::log_stats_(uint32_t now) {
  uint8_t open = 0;
  for (auto &c : this->clients_) {
    if (c.sock != nullptr) open++;
  }
  const Stats &s = this->stats_;
  // A data gap that is still open (no new telegram yet) counts too.
  uint32_t data_gap = s.max_data_gap_ms;
  if (this->has_data_ && now - this->last_update_ms_ > data_gap) data_gap = now - this->last_update_ms_;
  ESP_LOGD(TAG,
           "Last %" PRIu32 " s: clients=%u accepts=%" PRIu32 " requests=%" PRIu32 " exceptions=%" PRIu32
           " tid[repeat=%" PRIu32 " skipped=%" PRIu32 " jump=%" PRIu32 "] closed[peer=%" PRIu32 " error=%" PRIu32 " idle=%" PRIu32 " evicted=%" PRIu32 " invalid=%" PRIu32
           " short_write=%" PRIu32 "] max_request_gap=%" PRIu32 " ms max_data_gap=%" PRIu32
           " ms max_loop_gap=%" PRIu32 " ms",
           (now - this->stats_start_ms_) / 1000, open, s.accepts, s.requests, s.exceptions, s.tid_repeats, s.tid_skipped, s.tid_jumps, s.closed_peer,
           s.closed_error, s.closed_idle, s.closed_evicted, s.closed_invalid, s.closed_short_write,
           s.max_request_gap_ms, data_gap, s.max_loop_gap_ms);
  this->stats_ = Stats{};
  this->stats_start_ms_ = now;
}

void SDM630Emulator::accept_clients_() {
  while (true) {
    struct sockaddr_storage source_addr;
    socklen_t addr_len = sizeof(source_addr);
    auto sock = this->listen_->accept_loop_monitored((struct sockaddr *) &source_addr, &addr_len);
    if (!sock) break;
    sock->setblocking(false);

    char peername[socket::SOCKADDR_STR_LEN];
    sock->getpeername_to(peername);

    // Pick a free slot, otherwise evict the client that has been quiet the longest
    // (a charger that reconnects may leave a half-open connection behind).
    Client *slot = nullptr;
    for (auto &c : this->clients_) {
      if (c.sock == nullptr) {
        slot = &c;
        break;
      }
    }
    if (slot == nullptr) {
      slot = &this->clients_[0];
      for (auto &c : this->clients_) {
        if (c.last_active < slot->last_active) slot = &c;
      }
      this->close_client_(*slot, CloseReason::EVICTED);
    }
    ESP_LOGD(TAG, "Accepted %s", peername);
    this->stats_.accepts++;
    slot->sock = std::move(sock);
    slot->len = 0;
    slot->last_active = millis();
    slot->connected_at = slot->last_active;
    slot->last_request = 0;
    slot->requests = 0;
    slot->last_tid = 0;
    slot->last_fc = 0;
    slot->last_addr = 0;
    slot->last_count = 0;
    std::snprintf(slot->peer, sizeof(slot->peer), "%s", peername);
  }
}

void SDM630Emulator::service_client_(Client &c, uint32_t now) {
  if (now - c.last_active > CLIENT_IDLE_TIMEOUT_MS) {
    this->close_client_(c, CloseReason::IDLE);
    return;
  }

  ssize_t n = c.sock->read(c.buf + c.len, sizeof(c.buf) - c.len);
  if (n == 0) {
    this->close_client_(c, CloseReason::PEER);
    return;
  }
  if (n < 0) {
    if (errno != EWOULDBLOCK && errno != EAGAIN) {
      ESP_LOGW(TAG, "Read from %s failed: errno %d", c.peer, errno);
      this->close_client_(c, CloseReason::ERROR);
      return;
    }
  } else {
    c.len += static_cast<size_t>(n);
    c.last_active = now;
  }

  while (c.len >= 6) {
    int total = frame_length(c.buf, c.len);
    if (total < 0 || static_cast<size_t>(total) > sizeof(c.buf)) {
      ESP_LOGW(TAG, "Invalid Modbus frame from %s (%d bytes announced, %u buffered)", c.peer, total,
               static_cast<unsigned>(c.len));
      this->close_client_(c, CloseReason::INVALID);
      return;
    }
    if (c.len < static_cast<size_t>(total)) break;  // wait for the rest of the frame

    // MBAP header: transaction id (bytes 0-1), unit (6), function code (7), then address and count.
    uint16_t tid = static_cast<uint16_t>((c.buf[0] << 8) | c.buf[1]);
    uint8_t fc = c.buf[7];
    uint16_t addr = total >= 12 ? static_cast<uint16_t>((c.buf[8] << 8) | c.buf[9]) : 0;
    uint16_t count = total >= 12 ? static_cast<uint16_t>((c.buf[10] << 8) | c.buf[11]) : 0;

    this->stats_.requests++;
    c.requests++;
    if (c.requests <= TRACE_REQUESTS) {
      ESP_LOGD(TAG, "Request #%" PRIu32 " from %s: tid=%u unit=%u fc=%u addr=%u count=%u", c.requests, c.peer, tid,
               c.buf[6], fc, addr, count);
    }

    // Request cadence per client: a long gap here means the charger did not ask (or its request did
    // not arrive) while the connection stayed open. The transaction ids tell which of the two:
    //   same tid as before  -> the charger repeated a request (it never got our answer)
    //   tid skipped ahead   -> requests were sent that we never received
    //   next tid            -> nothing was sent in between (or the answer was lost and it moved on)
    if (c.last_request != 0) {
      uint32_t gap = now - c.last_request;
      if (gap > this->stats_.max_request_gap_ms) this->stats_.max_request_gap_ms = gap;

      uint16_t delta = static_cast<uint16_t>(tid - c.last_tid);
      if (delta == 0) {
        this->stats_.tid_repeats++;
      } else if (delta > 1 && delta < 100) {
        this->stats_.tid_skipped += delta - 1;
      } else if (delta != 1) {
        this->stats_.tid_jumps++;
      }

      if (gap > REQUEST_GAP_WARN_MS) {
        ESP_LOGW(TAG,
                 "No request from %s for %" PRIu32 " ms. Before: tid=%u fc=%u addr=%u count=%u. After: tid=%u fc=%u "
                 "addr=%u count=%u (tid step %u: 0=repeat, 1=next, >1=skipped)",
                 c.peer, gap, c.last_tid, c.last_fc, c.last_addr, c.last_count, tid, fc, addr, count, delta);
      }
    }
    c.last_request = now;
    c.last_tid = tid;
    c.last_fc = fc;
    c.last_addr = addr;
    c.last_count = count;

    Values values;
    bool ok = this->collect_values_(&values);
    uint8_t resp[MAX_RESPONSE_LEN];
    size_t rl = build_response(c.buf, static_cast<size_t>(total), ok ? &values : nullptr, this->unit_id_, resp);
    if (rl >= 9 && (resp[7] & 0x80)) {
      this->stats_.exceptions++;
      // Stale data is logged on its own (state change); log other exceptions, at most every 10 s.
      if (ok && now - this->last_exception_log_ms_ > 10000) {
        this->last_exception_log_ms_ = now;
        ESP_LOGW(TAG, "Exception 0x%02X for fc=%u from %s", resp[8], c.buf[7], c.peer);
      }
    }
    if (rl > 0) {
      ssize_t w = c.sock->write(resp, rl);
      if (w != static_cast<ssize_t>(rl)) {
        ESP_LOGW(TAG, "Short write to %s (%d of %u bytes, errno %d)", c.peer, static_cast<int>(w),
                 static_cast<unsigned>(rl), errno);
        this->close_client_(c, CloseReason::SHORT_WRITE);
        return;
      }
    }
    std::memmove(c.buf, c.buf + total, c.len - static_cast<size_t>(total));
    c.len -= static_cast<size_t>(total);
  }
}

void SDM630Emulator::loop() {
  if (this->listen_ == nullptr) return;

  uint32_t t = millis();
  if (this->last_loop_ms_ != 0) {
    uint32_t gap = t - this->last_loop_ms_;
    if (gap > this->stats_.max_loop_gap_ms) this->stats_.max_loop_gap_ms = gap;
    if (gap > LOOP_GAP_WARN_MS) ESP_LOGW(TAG, "Main loop did not run for %" PRIu32 " ms", gap);
  }
  this->last_loop_ms_ = t;

  if (this->listen_->ready()) this->accept_clients_();
  uint32_t now = millis();  // taken after accept: last_active of a new client is never newer than now
  for (auto &c : this->clients_) {
    if (c.sock != nullptr) this->service_client_(c, now);
  }
  if (now - this->stats_start_ms_ >= STATS_INTERVAL_MS) this->log_stats_(now);
}

}  // namespace sdm630_emulator
}  // namespace esphome
