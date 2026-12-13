#pragma once

/// @file radio_dual_sx1276.h
/// @brief Two-receiver composite driver for boards carrying a pair of SX1276 radios.
/// @ingroup hioc_radio
///
/// A single receiver can only ever be on one of the protocol's three channels, so it hears about a
/// third of the air. Devices answer within ~20 ms of a command and do not always answer on the
/// channel the command went out on, which is why a missed reply shows up as `saw_challenge=0` with
/// nothing received at all rather than as a late arrival — by the time a hop reaches the right
/// channel the reply is long gone.
///
/// Two radios covering two channels at once turn that third into two thirds. This class is the
/// whole feature: it presents one RadioDriver to the layers above, so ExchangeEngine, the hub loop
/// and the hop logic are untouched and keep working exactly as they do on a single-radio board.
///
/// Channel policy: the primary **behaves exactly like a single radio** — it does all transmitting,
/// follows every retune the hub asks for (a request's channel, the channel its answer comes back on,
/// the idle hop across all three) and reports its channel from get_current_freq(). The secondary
/// only ever listens, always on one of the two channels the primary is not on, and alternates between
/// them on every hop so both are swept. The hub sends requests on all three channels and expects the
/// answer on the request's channel, so pinning either radio to one channel would lose
/// replies a single radio would have heard; following the hub keeps the dual board a strict superset
/// of the single one.

#include "radio_interface.h"

namespace esphome {
namespace home_io_control {

/// @brief Composite RadioDriver over a pair of SX1276 receivers.
/// @ingroup hioc_radio
class RadioDualSX1276 : public RadioDriver {
 public:
  /// Takes ownership of both receivers and deletes them, so the hub's existing single
  /// `delete radio_` stays correct and neither half can outlive the composite.
  ///
  /// Injected rather than constructed in place: the composite's job is fan-in and channel
  /// pairing, none of which is SX1276-specific, and taking drivers lets that logic be tested
  /// against doubles instead of against register programming another suite already covers.
  /// @param primary   Receiver that transmits and holds the exchange's channel. Must not be null.
  /// @param secondary Receive-only companion, always on a channel the primary is not on. Must not be null.
  RadioDualSX1276(RadioDriver *primary, RadioDriver *secondary)
      : RadioDriver(nullptr), primary_(primary), secondary_(secondary) {}

  ~RadioDualSX1276() override {
    delete this->primary_;
    delete this->secondary_;
  }

  RadioDualSX1276(const RadioDualSX1276 &) = delete;
  RadioDualSX1276 &operator=(const RadioDualSX1276 &) = delete;

  /// @brief The channel the secondary moves to next.
  ///
  /// Alternates between the two channels the primary is not on. Never returns @p primary — a
  /// secondary that joined the primary would leave a third of the air unwatched while adding nothing.
  /// @param current Channel the secondary is on now.
  /// @param primary Channel the primary is on.
  /// @return The other channel of the two the primary leaves free (the first of them when
  ///         @p current is not one of them).
  [[nodiscard]] static uint32_t next_scan_channel(uint32_t current, uint32_t primary);

  /// @copydoc RadioDriver::init
  bool init() override;
  /// @copydoc RadioDriver::send_packet
  TxResult send_packet(const uint8_t *data, uint8_t len, const RadioTxConfig &tx_config) override;
  /// @copydoc RadioDriver::wait_for_packet
  bool wait_for_packet(RadioRxPacket &packet, uint32_t timeout_ms) override;
  /// @copydoc RadioDriver::check_for_packet
  bool check_for_packet(RadioRxPacket &packet) override;
  /// @copydoc RadioDriver::change_frequency
  void change_frequency(uint32_t freq_hz) override;
  /// @copydoc RadioDriver::set_mode_rx
  void set_mode_rx() override;
  /// @copydoc RadioDriver::set_mode_standby
  void set_mode_standby() override;
  /// @copydoc RadioDriver::read_rssi
  ///
  /// The primary's, because the only caller is listen-before-talk and the primary is the only
  /// radio that transmits — the channel the secondary happens to be watching says nothing about
  /// whether this hub may transmit.
  std::optional<int16_t> read_rssi() override { return this->primary_->read_rssi(); }
  /// @copydoc RadioDriver::reading_needs_retune
  [[nodiscard]] bool reading_needs_retune(uint32_t freq_hz) const override {
    return this->primary_->reading_needs_retune(freq_hz);
  }
  /// @copydoc RadioDriver::retune_for_reading
  ///
  ///
  /// The clear-channel check reads the primary's RSSI, so the primary moves; the secondary only
  /// steps aside if it was on that channel.
  void retune_for_reading(uint32_t freq_hz) override {
    this->primary_->retune_for_reading(freq_hz);
    this->follow_primary_(false);
  }
  /// @copydoc RadioDriver::cca_settle_us
  [[nodiscard]] uint32_t cca_settle_us() const override { return this->primary_->cca_settle_us(); }
  /// @copydoc RadioDriver::reception_in_progress
  ///
  /// Either radio: holding the hop while the secondary is mid-frame keeps it from being swept away.
  [[nodiscard]] bool reception_in_progress() override {
    // Both asked, not short-circuited: each expires its own hold latch when polled.
    const bool primary = this->primary_->reception_in_progress();
    const bool secondary = this->secondary_->reception_in_progress();
    return primary || secondary;
  }
  /// @copydoc RadioDriver::is_sync_detected
  bool is_sync_detected() override {
    return this->primary_->is_sync_detected() || this->secondary_->is_sync_detected();
  }
  /// @copydoc RadioDriver::is_preamble_detected
  bool is_preamble_detected() override {
    return this->primary_->is_preamble_detected() || this->secondary_->is_preamble_detected();
  }
  /// @copydoc RadioDriver::apply_tuning
  void apply_tuning(const TuningConfig &tuning) override {
    this->primary_->apply_tuning(tuning);
    this->secondary_->apply_tuning(tuning);
  }
  /// @copydoc RadioDriver::hop_dwell_ms
  ///
  /// The primary's. This answers a chip question — how long an SX1276 must sit on a channel before
  /// it can hear anything — and both halves are the same part, so either would give the same
  /// number.
  [[nodiscard]] uint16_t hop_dwell_ms(const TuningConfig &tuning) const override {
    return this->primary_->hop_dwell_ms(tuning);
  }
  /// @copydoc RadioDriver::has_fast_tx_rx_turnaround
  [[nodiscard]] bool has_fast_tx_rx_turnaround() const override { return true; }
  /// @copydoc RadioDriver::accepts_tuning
  [[nodiscard]] bool accepts_tuning(const TuningConfig &tuning) const override {
    return this->primary_->accepts_tuning(tuning) && this->secondary_->accepts_tuning(tuning);
  }
  /// @copydoc RadioDriver::preamble_bits_per_byte
  [[nodiscard]] uint8_t preamble_bits_per_byte() const override { return this->primary_->preamble_bits_per_byte(); }
  /// @copydoc RadioDriver::tx_air_time_us
  [[nodiscard]] uint32_t tx_air_time_us(uint8_t len, const RadioTxConfig &cfg) const override {
    return this->primary_->tx_air_time_us(len, cfg);
  }
  /// @copydoc RadioDriver::channel_check_ms
  [[nodiscard]] uint32_t channel_check_ms() const override { return this->primary_->channel_check_ms(); }
  /// @copydoc RadioDriver::tx_setup_ms
  [[nodiscard]] uint32_t tx_setup_ms() const override { return this->primary_->tx_setup_ms(); }
  /// @copydoc RadioDriver::response_preamble
  [[nodiscard]] uint16_t response_preamble() const override { return this->primary_->response_preamble(); }
  /// @brief Failed if either radio is unusable — a silent single-radio fallback would look like a
  /// working dual board while quietly halving its coverage.
  [[nodiscard]] bool is_failed() const override { return this->primary_->is_failed() || this->secondary_->is_failed(); }
  /// @copydoc RadioDriver::chip_name
  [[nodiscard]] const char *chip_name() const override { return "dual_sx1276"; }
  /// @copydoc RadioDriver::dump_debug
  void dump_debug() override;

 protected:
  /// Record the primary's channel as this driver's, and keep the secondary off it. With @p advance
  /// the secondary also steps to the other free channel (a hop: that is what sweeps both); without it
  /// the secondary only moves if the primary just landed on its channel.
  void follow_primary_(bool advance);
  /// Adopt a receiver's capture as this composite's own, so get_last_capture() describes the frame
  /// that was actually received rather than whichever radio happened to be polled last.
  void adopt_capture_(const RadioDriver &from) { this->last_capture_ = from.get_last_capture(); }

  RadioDriver *primary_;
  RadioDriver *secondary_;
};

}  // namespace home_io_control
}  // namespace esphome
