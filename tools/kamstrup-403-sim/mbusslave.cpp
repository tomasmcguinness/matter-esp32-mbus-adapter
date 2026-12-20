/*
 * M-Bus slave link layer (EN 13757-2). See mbusslave.h for wiring and credits.
 */
#include "mbusslave.h"

#include <string.h>

/* Access number, incremented on every response frame so the master can tell
 * a fresh telegram from a repeat. */
static uint8_t access_no = 0;

int16_t mbus_fill_byte = -1;
uint16_t mbus_tx_gap_us = MBUS_TX_GAP_US_DEFAULT;

uint8_t mbus_echo[MBUS_FRAME_MAX];
size_t mbus_echo_len = 0;

const char *mbus_rx_error = "";
size_t mbus_rx_len = 0;
uint32_t mbus_rx_skipped = 0;

/* Record why a frame was abandoned and how far it got, then fail. */
static int rx_fail(const char *why, size_t n) {
  mbus_rx_error = why;
  mbus_rx_len = n;
  return -1;
}

void mbus_id_bytes(uint8_t out[4]) {
  uint32_t v = KAM_SERIAL;
  for (int i = 0; i < 4; i++) {
    out[i] = (uint8_t)((v % 10) | (((v / 10) % 10) << 4));
    v /= 100;
  }
}

/* Wait up to timeout_ms for one byte. Returns -1 on timeout. */
static int read_byte_timeout(uint32_t timeout_ms) {
  uint32_t start = millis();
  while ((uint32_t)(millis() - start) < timeout_ms) {
    if (MBUS_SERIAL.available()) return MBUS_SERIAL.read();
  }
  return -1;
}

/* After transmitting: wait for the last stop bit to leave the UART, let the
 * HAT's comparator settle, then take whatever it echoed back. The buffer still
 * ends up empty, which is what the next mbus_get_response() needs - it just
 * keeps a copy on the way past. See mbus_echo in mbusslave.h. */
static void mbus_tx_done(void) {
  MBUS_SERIAL.flush();
  delay(MBUS_ECHO_DRAIN_MS);
  mbus_echo_len = 0;
  while (MBUS_SERIAL.available()) {
    int b = MBUS_SERIAL.read();
    if (mbus_echo_len < sizeof(mbus_echo)) mbus_echo[mbus_echo_len++] = (uint8_t)b;
  }
}

int mbus_get_response(uint8_t *pdata, size_t cap) {
  if (cap < 6) return rx_fail("receive buffer too small", 0);

  /* Hunt for a start byte. Everything else is bus-turnaround noise. */
  int b;
  for (;;) {
    if (!MBUS_SERIAL.available()) return 0;
    b = MBUS_SERIAL.read();
    if (b == MBUS_ACK || b == MBUS_FRAME_SHORT_START ||
        b == MBUS_FRAME_LONG_START)
      break;
    mbus_rx_skipped++;
  }

  size_t n = 0;
  pdata[n++] = (uint8_t)b;

  size_t expected;
  if (b == MBUS_ACK) {
    return 1; /* single character */
  } else if (b == MBUS_FRAME_SHORT_START) {
    expected = 5; /* 10 C A CS 16 */
  } else {
    /* Long/control frame: 68 L L 68 <L user bytes> CS 16. Each byte is stored
     * as it arrives so a failure can show how far the header got. */
    int len = read_byte_timeout(MBUS_GAP_MS);
    if (len < 0) return rx_fail("timeout waiting for L", n);
    pdata[n++] = (uint8_t)len;
    int len2 = read_byte_timeout(MBUS_GAP_MS);
    if (len2 < 0) return rx_fail("timeout waiting for second L", n);
    pdata[n++] = (uint8_t)len2;
    int start2 = read_byte_timeout(MBUS_GAP_MS);
    if (start2 < 0) return rx_fail("timeout waiting for second 68", n);
    pdata[n++] = (uint8_t)start2;
    if (len != len2) return rx_fail("L fields differ", n);
    if (start2 != MBUS_FRAME_LONG_START) return rx_fail("second start byte is not 68", n);
    expected = 4 + (size_t)len + 2;
  }
  if (expected > cap) return rx_fail("frame longer than receive buffer", n);

  while (n < expected) {
    b = read_byte_timeout(MBUS_GAP_MS);
    /* partial frame - resync on the next start byte */
    if (b < 0) return rx_fail("timeout mid-frame (inter-byte gap too long)", n);
    pdata[n++] = (uint8_t)b;
  }

  if (pdata[expected - 1] != MBUS_FRAME_STOP) return rx_fail("stop byte is not 16", n);

  /* Checksum is the plain 8-bit sum of the user-data bytes only:
   * from C up to (not including) the checksum itself. */
  size_t first = (pdata[0] == MBUS_FRAME_SHORT_START) ? 1 : 4;
  uint8_t cs = 0;
  for (size_t i = first; i < expected - 2; i++) cs += pdata[i];
  if (cs != pdata[expected - 2]) return rx_fail("checksum mismatch", n);

  return (int)expected;
}

int mbus_build_frame(uint8_t c_field, uint8_t address,
                     const uint8_t *records, uint8_t records_len,
                     uint8_t *frame, size_t cap) {
  const uint8_t header_len = 3 + 12; /* C A CI + 12-byte fixed header */
  const uint8_t l = (uint8_t)(header_len + records_len);
  const size_t total = 4 + (size_t)l + 2;
  if (total > cap) return -1;

  uint8_t id[4];
  mbus_id_bytes(id);

  size_t i = 0;
  frame[i++] = MBUS_FRAME_LONG_START;
  frame[i++] = l;
  frame[i++] = l;
  frame[i++] = MBUS_FRAME_LONG_START;

  frame[i++] = c_field;
  frame[i++] = address;
  frame[i++] = MBUS_CI_RSP_LONG;

  frame[i++] = id[0]; /* identification number, BCD, LSB first */
  frame[i++] = id[1];
  frame[i++] = id[2];
  frame[i++] = id[3];
  frame[i++] = (uint8_t)(KAM_MANUFACTURER & 0xFF);
  frame[i++] = (uint8_t)(KAM_MANUFACTURER >> 8);
  frame[i++] = KAM_VERSION;
  frame[i++] = KAM_MEDIUM;
  frame[i++] = access_no++;
  /* Status and signature are 00 00 00 on a healthy meter - the telegram's
   * longest run of space bits, and so the first thing to fail on a marginal
   * bus. mbus_fill_byte replaces them for the pattern test. */
  frame[i++] = (mbus_fill_byte >= 0) ? (uint8_t)mbus_fill_byte : KAM_STATUS;
  frame[i++] = (mbus_fill_byte >= 0) ? (uint8_t)mbus_fill_byte : 0x00; /* signature, */
  frame[i++] = (mbus_fill_byte >= 0) ? (uint8_t)mbus_fill_byte : 0x00; /* unused     */

  memcpy(&frame[i], records, records_len);
  i += records_len;

  uint8_t cs = 0;
  for (size_t c = 4; c < i; c++) cs += frame[c];
  frame[i++] = cs;
  frame[i++] = MBUS_FRAME_STOP;

  return (int)i;
}

void mbus_transmit(const uint8_t *frame, size_t len) {
  if (mbus_tx_gap_us == 0) {
    MBUS_SERIAL.write(frame, len);
  } else {
    /* Byte at a time, letting the line idle at mark in between. flush() first
     * so the gap lands after the character has actually left the UART rather
     * than after it was queued. */
    for (size_t i = 0; i < len; i++) {
      MBUS_SERIAL.write(frame[i]);
      MBUS_SERIAL.flush();
      delayMicroseconds(mbus_tx_gap_us);
    }
  }
  mbus_tx_done();
}

void mbus_send_ack(void) {
  delay(random(1, 10)); /* small jitter, in case something else is talking */
  MBUS_SERIAL.write((uint8_t)MBUS_ACK);
  mbus_tx_done();
}
