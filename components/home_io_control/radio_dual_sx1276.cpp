/// @file radio_dual_sx1276.cpp
/// @brief Two-receiver composite driver implementation.
/// @ingroup hioc_radio

#include "radio_dual_sx1276.h"

#include "esphome/core/application.h"

#include <cinttypes>
#include "esphome/core/log.h"

namespace esphome {
namespace home_io_control {

static const char *const TAG = "home_io_control.dual_sx1276";

uint32_t RadioDualSX1276::next_scan_channel(uint32_t current, uint32_t primary) {
  uint32_t free[2]{};
  size_t n = 0;
  for (uint32_t ch : {FREQ_CH1, FREQ_CH2, FREQ_CH3}) {
    if (ch != primary && n < 2)
      free[n++] = ch;
  }
  return current == free[0] ? free[1] : free[0];
}

void RadioDualSX1276::follow_primary_(bool advance) {
  const uint32_t primary = this->primary_->get_current_freq();
  const uint32_t secondary = this->secondary_->get_current_freq();
  if (advance || secondary == primary)
    this->secondary_->change_frequency(next_scan_channel(secondary, primary));
  this->current_freq_ = primary;
}

bool RadioDualSX1276::init() {
  if (!this->primary_->init()) {
    ESP_LOGE(TAG, "Primary SX1276 failed to initialize");
    return false;
  }
  if (!this->secondary_->init()) {
    // Deliberately fatal rather than degrading to one radio. A board configured for two receivers
    // that silently runs on one would present as healthy while missing a third of the air, and the
    // resulting intermittent "no reply" failures are exactly the kind that cost days to diagnose.
    ESP_LOGE(TAG, "Secondary SX1276 failed to initialize");
    return false;
  }
  // Start where a single radio starts, with the secondary on another channel.
  this->primary_->change_frequency(FREQ_CH2);
  this->secondary_->change_frequency(FREQ_CH1);
  this->current_freq_ = FREQ_CH2;
  ESP_LOGI(TAG, "Dual SX1276 initialized (primary + secondary receiver)");
  return true;
}

TxResult RadioDualSX1276::send_packet(const uint8_t *data, uint8_t len, const RadioTxConfig &tx_config) {
  // Only the primary transmits, and it stays on the frame's channel afterwards: the answer comes back
  // there. The secondary stays in receive throughout, so a frame on its channel during or right after
  // this transmission is still captured.
  const TxResult result = this->primary_->send_packet(data, len, tx_config);
  this->follow_primary_(false);
  return result;
}

bool RadioDualSX1276::wait_for_packet(RadioRxPacket &packet, uint32_t timeout_ms) {
  this->clear_last_capture();
  packet = RadioRxPacket{};

  const uint32_t start = millis();
  while (true) {
    // Poll both every pass rather than waiting on one: a blocking wait on either radio would spend
    // the whole window deaf to the other, which is the entire thing this class exists to avoid.
    if (this->primary_->check_for_packet(packet)) {
      this->adopt_capture_(*this->primary_);
      return true;
    }
    if (this->secondary_->check_for_packet(packet)) {
      this->adopt_capture_(*this->secondary_);
      return true;
    }
    if (millis() - start > timeout_ms)
      return false;
    App.feed_wdt();
    delay(1);
  }
}

bool RadioDualSX1276::check_for_packet(RadioRxPacket &packet) {
  if (this->primary_->check_for_packet(packet)) {
    this->adopt_capture_(*this->primary_);
    return true;
  }
  if (this->secondary_->check_for_packet(packet)) {
    this->adopt_capture_(*this->secondary_);
    return true;
  }
  return false;
}

void RadioDualSX1276::change_frequency(uint32_t freq_hz) {
  // The primary goes where the hub asks, like a single radio; each hop also moves the secondary to
  // the other free channel, so the pair sweeps all three between them.
  this->primary_->change_frequency(freq_hz);
  this->follow_primary_(true);
}

void RadioDualSX1276::set_mode_rx() {
  this->primary_->set_mode_rx();
  this->secondary_->set_mode_rx();
}

void RadioDualSX1276::set_mode_standby() {
  this->primary_->set_mode_standby();
  this->secondary_->set_mode_standby();
}

void RadioDualSX1276::dump_debug() {
  ESP_LOGCONFIG(TAG, "  Dual SX1276 Diagnostic:");
  ESP_LOGCONFIG(TAG, "    Primary channel: %" PRIu32 " Hz", this->primary_->get_current_freq());
  this->primary_->dump_debug();
  ESP_LOGCONFIG(TAG, "    Secondary channel: %" PRIu32 " Hz", this->secondary_->get_current_freq());
  this->secondary_->dump_debug();
}

}  // namespace home_io_control
}  // namespace esphome
