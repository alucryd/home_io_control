#include "radio_dual_sx1276.h"

#include "exchange_engine.h"

#include "test_helpers.h"
#include "stubs/radio_test_common.h"

#include <set>

using namespace esphome::home_io_control;

// ============================================================================
// RadioDualSX1276 test suite
// ============================================================================
// The composite's whole job is that neither receiver's state is lost: a frame arriving on either
// one must reach the caller, and the pair must cover two different channels at all times.

/// The composite owns its receivers, so hand it MockRadios and keep borrowed pointers to drive
/// them. Nothing here exercises SX1276 register programming — radio_sx1276_test.cpp covers that.
/// What is under test is fan-in and channel pairing, which is all this class actually does.
struct DualFixture {
  MockRadio *primary;
  MockRadio *secondary;
  RadioDualSX1276 radio;

  DualFixture() : primary(new MockRadio()), secondary(new MockRadio()), radio(primary, secondary) {
    primary->set_deliver_on_check(true);
    secondary->set_deliver_on_check(true);
  }
};

static RadioRxPacket make_packet(uint8_t marker) {
  RadioRxPacket pkt{};
  pkt.len = 1;
  pkt.data[0] = marker;
  return pkt;
}

// --- Channel policy ------------------------------------------------------

TEST(RadioDualSX1276, ScanChannelAlternatesAndNeverTakesThePrimarysChannel) {
  // A secondary on the primary's channel would duplicate it and leave a third of the air unwatched.
  for (uint32_t primary : {FREQ_CH1, FREQ_CH2, FREQ_CH3}) {
    std::set<uint32_t> seen;
    uint32_t ch = primary;  // the case follow_primary_() has to fix: secondary landed on the primary
    for (int i = 0; i < 4; i++) {
      ch = RadioDualSX1276::next_scan_channel(ch, primary);
      EXPECT_NE(ch, primary);
      seen.insert(ch);
    }
    EXPECT_EQ(seen.size(), 2u) << "the secondary must alternate over both free channels";
  }
}

TEST(RadioDualSX1276, HoppingMovesThePrimaryAndKeepsTheSecondaryOnAnotherChannel) {
  DualFixture f;
  f.radio.init();

  std::set<uint32_t> secondary_seen;
  for (uint32_t ch : {FREQ_CH3, FREQ_CH1, FREQ_CH2, FREQ_CH3, FREQ_CH1, FREQ_CH2}) {
    f.radio.change_frequency(ch);
    EXPECT_EQ(f.primary->get_current_freq(), ch) << "the primary follows the hub like a single radio";
    EXPECT_EQ(f.radio.get_current_freq(), ch);
    EXPECT_NE(f.secondary->get_current_freq(), ch) << "the pair must always cover two channels";
    secondary_seen.insert(f.secondary->get_current_freq());
  }
  EXPECT_EQ(secondary_seen.size(), 3u) << "over a full walk the secondary visits every channel";
}

TEST(RadioDualSX1276, TheAnswerIsAwaitedOnTheRequestsChannel) {
  // Requests go out on any channel and the answer comes back on the same one: the primary must stay
  // there after the send, and the secondary step aside if it was on it.
  DualFixture f;
  f.radio.init();  // primary CH2, secondary CH1

  RadioTxConfig cfg;
  cfg.freq_hz = FREQ_CH1;
  cfg.preamble_len = SHORT_PREAMBLE;
  const uint8_t frame[] = {0xC8, 0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x31};
  f.radio.send_packet(frame, sizeof(frame), cfg);

  EXPECT_EQ(f.primary->get_current_freq(), FREQ_CH1);
  EXPECT_EQ(f.radio.get_current_freq(), FREQ_CH1);
  EXPECT_NE(f.secondary->get_current_freq(), FREQ_CH1);
}

// --- Receive fan-in --------------------------------------------------------

TEST(RadioDualSX1276, AFrameOnTheSecondaryReachesTheCaller) {
  // The failure this whole class exists to prevent: a reply arriving on the channel the primary is
  // not watching must not be lost.
  DualFixture f;
  f.secondary->queue_rx(make_packet(0xBB));

  RadioRxPacket got{};
  ASSERT_TRUE(f.radio.wait_for_packet(got, 500));
  EXPECT_EQ(got.data[0], 0xBB);
}

TEST(RadioDualSX1276, AFrameOnThePrimaryReachesTheCaller) {
  DualFixture f;
  f.primary->queue_rx(make_packet(0xAA));

  RadioRxPacket got{};
  ASSERT_TRUE(f.radio.wait_for_packet(got, 500));
  EXPECT_EQ(got.data[0], 0xAA);
}

TEST(RadioDualSX1276, WaitReturnsFalseWhenNeitherReceiverHearsAnything) {
  DualFixture f;
  RadioRxPacket got{};
  EXPECT_FALSE(f.radio.wait_for_packet(got, 5));
  EXPECT_EQ(got.len, 0u) << "a timed-out wait must not hand back a stale packet";
}

TEST(RadioDualSX1276, OnlyThePrimaryTransmits) {
  // A second transmitter would double this hub's air time for nothing; the second radio exists to
  // stop frames being missed, not to send more of them.
  DualFixture f;
  RadioTxConfig cfg;
  cfg.freq_hz = FREQ_CH2;
  cfg.preamble_len = SHORT_PREAMBLE;
  const uint8_t frame[] = {0xC8, 0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x31};
  f.radio.send_packet(frame, sizeof(frame), cfg);

  EXPECT_EQ(f.primary->get_send_count(), 1);
  EXPECT_EQ(f.secondary->get_send_count(), 0) << "the secondary must stay in receive throughout";
}

// --- Composite identity ----------------------------------------------------

TEST(RadioDualSX1276, IdentifiesItselfAsThePair) {
  DualFixture f;
  EXPECT_FALSE(f.radio.is_failed()) << "a freshly constructed pair is not failed";
  EXPECT_STREQ(f.radio.chip_name(), "dual_sx1276");
  EXPECT_TRUE(f.radio.has_fast_tx_rx_turnaround()) << "both halves are SX1276s";
}

// ============================================================================
// Integration with the hub's own rotation: ExchangeEngine::hop_frequency() derives its next channel
// from get_current_freq() and loops until it is not `skip_freq`, so the composite must report the
// channel it really moved to.
// ============================================================================

TEST(RadioDualSX1276, TheEnginesHopWalksThePrimaryAndSkipsTheRequestChannel) {
  auto *primary = new MockRadio();
  auto *secondary = new MockRadio();
  RadioDualSX1276 dual(primary, secondary);
  dual.init();
  RadioDriver *as_driver = &dual;

  TuningConfig tuning;
  ExchangeEngine engine(&as_driver, test::OWN_ID, test::TEST_SYSTEM_KEY, &tuning);

  // 0 is "skip nothing" (ROTATE_ALL_CHANNELS); the others are what ROTATE_SKIPPING_REQUEST passes
  // for each possible request channel.
  for (uint32_t skip :
       {0u, static_cast<uint32_t>(FREQ_CH1), static_cast<uint32_t>(FREQ_CH2), static_cast<uint32_t>(FREQ_CH3)}) {
    std::set<uint32_t> visited;
    for (int i = 0; i < 4; i++) {
      engine.hop_frequency(skip);
      EXPECT_NE(primary->get_current_freq(), skip);
      EXPECT_NE(secondary->get_current_freq(), primary->get_current_freq());
      visited.insert(primary->get_current_freq());
    }
    EXPECT_EQ(visited.size(), skip == 0 ? 3u : 2u) << "the primary walks every allowed channel for skip=" << skip;
  }
}

TEST(RadioDualSX1276, AChannelCheckMeasuresTheRequestedChannelOnThePrimary) {
  DualFixture f;
  f.radio.init();  // secondary on CH1

  (void) f.radio.measure_channel_level(FREQ_CH1);
  ASSERT_FALSE(f.primary->rssi_read_freqs().empty());
  EXPECT_EQ(f.primary->rssi_read_freqs().back(), FREQ_CH1);
  EXPECT_NE(f.secondary->get_current_freq(), FREQ_CH1) << "the secondary steps aside, it does not duplicate";
}
