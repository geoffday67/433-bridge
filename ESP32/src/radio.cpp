/*
 * CC1101 radio: SPI access, reset, wiring self-test, configuration, health check, and
 * frame receive/transmit for the radio protocol.
 * Ported from Advent lights/E07/Radio.X (radio.c, selftest.c; transmit from modem_main.c,
 * receive from rx_main.c).
 */
#include "radio.h"

#include <SPI.h>
#include <string.h>

#include "cc1101.h"

#define READY_TIMEOUT_US 10000  // CHIP_RDYn wait, as radio.c (1000 x 10 us)
#define STATE_TIMEOUT_US 2000   // IDLE, or TX start including calibration (~0.8 ms)
#define TX_END_TIMEOUT_US 10000 // Longest frame is ~2.3 ms on air
#define LOG(fmt, ...) printf("[radio] " fmt "\n", ##__VA_ARGS__)

static SemaphoreHandle_t mutex;
static const SPISettings spi_settings(RADIO_SPI_HZ, MSBFIRST, SPI_MODE0);
static bool ready_timeout;  // Set when any access timed out waiting for CHIP_RDYn
static SemaphoreHandle_t eop_sem;  // Given on each GDO2 falling edge (end of packet)

class Lock {
 public:
  Lock() { xSemaphoreTakeRecursive(mutex, portMAX_DELAY); }
  ~Lock() { xSemaphoreGiveRecursive(mutex); }
};

// ---------------------------------------------------------------------------
// Configuration, unchanged from Advent lights/E07/Radio.X/radio.c:
//
// 433.92 MHz, GFSK, 250 kBaud, 127 kHz deviation, 541 kHz RX filter.
// Values from TI SmartRF Studio 7 (v2.31) preset "Data rate: 250 kBaud, Dev.: 127 kHz,
// Mod.: GFSK, RX BW: 540 kHz, Optimized for sensitivity" (cc1101/settings/ts_setting16.xml),
// with the changes marked. That preset is for 868 MHz; the frequency, TEST0 and packet
// settings are adjusted here. Registers not listed stay at their post-SRES defaults.

static const uint8_t radio_config[][2] = {
  { CC1101_IOCFG2,   0x06 },  // Changed: GDO2 asserts on sync word, deasserts at end of packet
  { CC1101_IOCFG0,   0x2E },  // GDO0 high-Z; stops the default clock output
  { CC1101_PKTLEN,   0x3D },  // Changed: max 61-byte payload (fits FIFO with length + 2 status bytes)
  { CC1101_PKTCTRL0, 0x05 },  // Changed: variable length (first byte), CRC on, no whitening
  { CC1101_FSCTRL1,  0x0C },  // IF = 26 MHz / 1024 * 12 = 304.7 kHz
  { CC1101_FREQ2,    0x10 },  // Changed: FREQ = 0x10B071 -> 433.9198 MHz
  { CC1101_FREQ1,    0xB0 },
  { CC1101_FREQ0,    0x71 },
  { CC1101_MDMCFG4,  0x2D },  // RX BW = 26 MHz / (8 * (4 + 2)) = 541.7 kHz; DRATE_E = 13
  { CC1101_MDMCFG3,  0x3B },  // DRATE_M = 59 -> 249.94 kBaud
  { CC1101_MDMCFG2,  0x13 },  // GFSK, 30/32 sync bits, DC filter on
  { CC1101_DEVIATN,  0x62 },  // Deviation = 126.95 kHz
  { CC1101_MCSM0,    0x18 },  // Calibrate on IDLE -> RX/TX
  { CC1101_FOCCFG,   0x1D },
  { CC1101_BSCFG,    0x1C },
  { CC1101_AGCCTRL2, 0xC7 },
  { CC1101_AGCCTRL1, 0x00 },
  { CC1101_AGCCTRL0, 0xB0 },
  { CC1101_WORCTRL,  0xFB },
  { CC1101_FREND1,   0xB6 },
  { CC1101_FREND0,   0x10 },  // PA_POWER = 0: PATABLE[0] only, no ramping
  { CC1101_FSCAL3,   0xEA },
  { CC1101_FSCAL2,   0x2A },
  { CC1101_FSCAL1,   0x00 },
  { CC1101_FSCAL0,   0x1F },
  { CC1101_TEST0,    0x0B },  // Changed from 0x09: VCO selection calibration enabled (reset value)
};
#define N_CONFIG (sizeof radio_config / sizeof radio_config[0])

// SmartRF Studio PA table, CC1101 434 MHz (non-ramping): 0xC0 = +10 dBm, as the
// Advent Lights modem.
#define PA_SETTING 0xC0

// Bridge-only setting, written on top of the shared configuration (as rx_main.c does
// for the receivers). MCSM1 = 0x33:
//   CCA_MODE = 3 (reset value): channel clear unless RSSI is above the threshold or a
//                packet is being received; STX from RX only transmits when clear.
//   RXOFF_MODE = IDLE (reset value): after a packet, wait in IDLE to be read.
//   TXOFF_MODE = RX: after transmitting, go straight to RX, without the IDLE -> RX
//                calibration, so the reply is caught.
static const uint8_t bridge_config[][2] = {
  { CC1101_MCSM1, 0x33 },
};

typedef struct {
  const uint8_t (*regs)[2];
  size_t n;
} reg_table_t;

static const reg_table_t tables[] = {
  { radio_config, N_CONFIG },
  { bridge_config, sizeof bridge_config / sizeof bridge_config[0] },
};
#define N_TABLES (sizeof tables / sizeof tables[0])

// FSCAL3..0 are rewritten by every frequency synthesiser calibration, so the health
// check doesn't compare them.
static bool changes_on_calibration(uint8_t addr) {
  return addr >= CC1101_FSCAL3 && addr <= CC1101_FSCAL0;
}

// ---------------------------------------------------------------------------
// SPI access

// Wait for SO to go low (CHIP_RDYn) with CSn already low
static bool wait_ready() {
  uint32_t t0 = micros();
  while (digitalRead(RADIO_PIN_MISO)) {
    if (micros() - t0 > READY_TIMEOUT_US) {
      ready_timeout = true;
      return false;
    }
  }
  return true;
}

static void end_access() {
  digitalWrite(RADIO_PIN_CS, HIGH);
  SPI.endTransaction();
}

// CSn low and wait for the chip. On timeout CSn is raised again and false returned.
static bool begin_access() {
  SPI.beginTransaction(spi_settings);
  digitalWrite(RADIO_PIN_CS, LOW);
  if (wait_ready()) return true;
  end_access();
  return false;
}

static uint8_t read_reg(uint8_t addr) {
  if (!begin_access()) return 0xFF;
  SPI.transfer(addr | CC1101_READ);
  uint8_t v = SPI.transfer(0x00);
  end_access();
  return v;
}

// Status registers (0x30-0x3D) need the burst bit, otherwise the address is a strobe
static uint8_t read_status(uint8_t addr) {
  return read_reg(addr | CC1101_BURST);
}

// Status registers that change while the radio runs (MARCSTATE, RXBYTES, TXBYTES) can
// be read wrongly if they change during the read (CC1101 errata, SPI read
// synchronisation): read until two consecutive values agree.
static uint8_t read_status_stable(uint8_t addr) {
  uint8_t a = read_status(addr);
  for (int i = 0; i < 8; i++) {
    uint8_t b = read_status(addr);
    if (a == b) break;
    a = b;
  }
  return a;
}

static void write_reg(uint8_t addr, uint8_t value) {
  if (!begin_access()) return;
  SPI.transfer(addr);
  SPI.transfer(value);
  end_access();
}

static void read_burst(uint8_t addr, uint8_t *data, size_t n) {
  if (!begin_access()) {
    memset(data, 0, n);
    return;
  }
  SPI.transfer(addr | CC1101_READ | CC1101_BURST);
  while (n--) *data++ = SPI.transfer(0x00);
  end_access();
}

static void write_burst(uint8_t addr, const uint8_t *data, size_t n) {
  if (!begin_access()) return;
  SPI.transfer(addr | CC1101_BURST);
  while (n--) SPI.transfer(*data++);
  end_access();
}

// Send a command strobe; returns the chip status byte (0xFF if the chip didn't respond)
static uint8_t strobe(uint8_t cmd) {
  if (!begin_access()) return 0xFF;
  uint8_t status = SPI.transfer(cmd);
  end_access();
  return status;
}

// Manual reset, CC1101 datasheet Section 19.1.2 (as radio.c). SCLK is left at its idle
// low: the datasheet's SCLK = 1 only matters with pin control mode enabled, which it
// isn't after power-on and is never set here.
static bool reset() {
  SPI.beginTransaction(spi_settings);
  digitalWrite(RADIO_PIN_CS, LOW);  // Strobe CSn low/high
  delayMicroseconds(10);
  digitalWrite(RADIO_PIN_CS, HIGH);
  delayMicroseconds(50);            // Hold high for at least 40 us

  digitalWrite(RADIO_PIN_CS, LOW);
  bool ok = wait_ready();           // Crystal running, chip ready
  if (ok) {
    SPI.transfer(CC1101_SRES);
    ok = wait_ready();              // SO goes low again when reset is complete
  }
  end_access();
  return ok;
}

// ---------------------------------------------------------------------------
// Wiring self-test (from selftest.c). Leaves the radio in its reset state.

static radio_err_t check_id(uint8_t *partnum, uint8_t *version) {
  *partnum = read_status(CC1101_PARTNUM);
  *version = read_status(CC1101_VERSION);
  // PARTNUM is 0x00 on the CC1101, which a stuck-low SO would also give, so VERSION is
  // what proves the link: 0x00 or 0xFF means SO is stuck.
  if (*partnum == 0x00 && *version != 0x00 && *version != 0xFF) return RADIO_OK;
  return RADIO_ERR_ID;
}

static radio_err_t selftest() {
  uint8_t partnum, version;

  if (!reset()) {
    LOG("FAIL: SO did not go low with CSn low (power; CSn GPIO%d / E07 pad 19; "
        "SO GPIO%d / pad 16)", RADIO_PIN_CS, RADIO_PIN_MISO);
    return RADIO_ERR_NO_RESPONSE;
  }

  if (check_id(&partnum, &version) != RADIO_OK) {
    LOG("FAIL: PARTNUM 0x%02X VERSION 0x%02X, expected 0x00 and not 0x00/0xFF "
        "(SO GPIO%d / pad 16, SCK GPIO%d / pad 18)", partnum, version, RADIO_PIN_MISO,
        RADIO_PIN_SCK);
    return RADIO_ERR_ID;
  }
  LOG("PARTNUM 0x%02X VERSION 0x%02X", partnum, version);

  // 1. SPI data path: every value written to FREQ1 (all 8 bits R/W) and read back
  int bad = 0;
  for (int v = 0; v < 256; v++) {
    write_reg(CC1101_FREQ1, (uint8_t)v);
    if (read_reg(CC1101_FREQ1) != (uint8_t)v) bad++;
  }
  if (bad) {
    LOG("FAIL: SPI: %d of 256 values read back wrong (SI GPIO%d / pad 17, SO GPIO%d / "
        "pad 16, SCK GPIO%d / pad 18)", bad, RADIO_PIN_MOSI, RADIO_PIN_MISO, RADIO_PIN_SCK);
    return RADIO_ERR_SPI;
  }

  // 2. CSn: a burst write only ends when CSn goes high. If CSn stays low at the radio,
  //    the single write and reads that follow are taken as more burst data.
  static const uint8_t pattern[2] = { 0xA5, 0x5A };
  write_burst(CC1101_FREQ1, pattern, 2);  // FREQ1, FREQ0
  write_reg(CC1101_PKTLEN, 0xC3);
  uint8_t f1 = read_reg(CC1101_FREQ1);
  uint8_t f0 = read_reg(CC1101_FREQ0);
  uint8_t pl = read_reg(CC1101_PKTLEN);
  if (f1 != 0xA5 || f0 != 0x5A || pl != 0xC3) {
    LOG("FAIL: CSn: burst write did not end, so CSn is not going high at the radio "
        "(GPIO%d / pad 19)", RADIO_PIN_CS);
    return RADIO_ERR_CSN;
  }

  // 3. GDO lines forced to opposite levels and read with CSn high. SO carries GDO1 only
  //    while CSn is high, so a wrong GDO1 level means CSn isn't going high. GPIO34/35
  //    have no pull resistors, so an open joint floats and may occasionally pass.
  write_reg(CC1101_IOCFG1, CC1101_GDO_HW0);
  write_reg(CC1101_IOCFG2, CC1101_GDO_HW0 | CC1101_GDO_INV);
  write_reg(CC1101_IOCFG0, CC1101_GDO_HW0);
  delayMicroseconds(20);
  int a_so = digitalRead(RADIO_PIN_MISO), a_g2 = digitalRead(RADIO_PIN_GDO2),
      a_g0 = digitalRead(RADIO_PIN_GDO0);  // Expect 0, 1, 0
  write_reg(CC1101_IOCFG1, CC1101_GDO_HW0 | CC1101_GDO_INV);
  write_reg(CC1101_IOCFG2, CC1101_GDO_HW0);
  write_reg(CC1101_IOCFG0, CC1101_GDO_HW0 | CC1101_GDO_INV);
  delayMicroseconds(20);
  int b_so = digitalRead(RADIO_PIN_MISO), b_g2 = digitalRead(RADIO_PIN_GDO2),
      b_g0 = digitalRead(RADIO_PIN_GDO0);  // Expect 1, 0, 1

  // Back to reset values (GDO1 high-Z on SO again) whatever the result
  if (!reset()) return RADIO_ERR_NO_RESPONSE;

  radio_err_t err = RADIO_OK;
  if (!(a_g2 && !b_g2)) {
    LOG("FAIL: GDO2 not seen on GPIO%d (E07 pad 14)", RADIO_PIN_GDO2);
    err = RADIO_ERR_GDO;
  }
  if (!(!a_so && b_so)) {
    LOG("FAIL: GDO1 not seen on SO (GPIO%d) with CSn high: CSn not going high at the "
        "radio (GPIO%d / pad 19)", RADIO_PIN_MISO, RADIO_PIN_CS);
    err = RADIO_ERR_GDO;
  }
  if (!(!a_g0 && b_g0)) {
    // GDO0 isn't used yet, so this is only a warning
    LOG("warning: GDO0 not seen on GPIO%d (E07 pad 15)", RADIO_PIN_GDO0);
  }
  return err;
}

// ---------------------------------------------------------------------------
// Configuration

// Write the configuration and read it back. Returns the number of mismatches.
static int configure() {
  int errors = 0;

  for (size_t t = 0; t < N_TABLES; t++) {
    for (size_t i = 0; i < tables[t].n; i++) write_reg(tables[t].regs[i][0], tables[t].regs[i][1]);
  }
  write_reg(CC1101_PATABLE, PA_SETTING);  // Single write goes to PATABLE[0]

  for (size_t t = 0; t < N_TABLES; t++) {
    for (size_t i = 0; i < tables[t].n; i++) {
      uint8_t addr = tables[t].regs[i][0], want = tables[t].regs[i][1];
      uint8_t v = read_reg(addr);
      if (v != want) {
        errors++;
        LOG("  reg 0x%02X wrote 0x%02X read 0x%02X", addr, want, v);
      }
    }
  }
  return errors;
}

// ---------------------------------------------------------------------------
// Frames

static void IRAM_ATTR gdo2_isr() {
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(eop_sem, &woken);
  if (woken) portYIELD_FROM_ISR();
}

static uint8_t marcstate() {
  return read_status_stable(CC1101_MARCSTATE) & 0x1F;
}

static uint8_t tx_bytes() {
  return read_status_stable(CC1101_TXBYTES) & 0x7F;
}

// Poll MARCSTATE until it equals 'state' or timeout_us passes. Returns the last state.
static uint8_t wait_marcstate(uint8_t state, uint32_t timeout_us) {
  uint32_t t0 = micros();
  uint8_t s;
  do {
    s = marcstate();
  } while (s != state && micros() - t0 < timeout_us);
  return s;
}

// IDLE, flush both FIFOs, enter RX
static void listen_locked() {
  strobe(CC1101_SIDLE);
  wait_marcstate(MARC_IDLE, STATE_TIMEOUT_US);
  strobe(CC1101_SFRX);
  strobe(CC1101_SFTX);
  xSemaphoreTake(eop_sem, 0);  // Forget any edge from before
  strobe(CC1101_SRX);
}

// After STX: wait for the transmission to start.
//  from_rx: STX was given in RX, so CCA applied. CCA is decided when the strobe
//           arrives; a radio still in RX with the frame unsent after 100 us was blocked.
//  wake:    the TX FIFO is empty (long preamble), so the radio stays in TX until the
//           frame is written; otherwise a short frame may already have gone.
static radio_err_t wait_tx_start(bool from_rx, bool wake) {
  if (from_rx) delayMicroseconds(100);
  uint32_t t0 = micros();
  for (;;) {
    uint8_t s = marcstate();
    if (s == MARC_TX || s == MARC_TX_END) return RADIO_OK;
    if (s == MARC_RX) {
      if (!wake && tx_bytes() == 0) return RADIO_OK;  // Short frame already sent
      if (from_rx) return RADIO_ERR_CHANNEL_BUSY;
    }
    if (s == MARC_TXFIFO_UNDERFLOW || micros() - t0 > STATE_TIMEOUT_US) return RADIO_ERR_TX;
  }
}

// Wait for the end of the frame: TXOFF_MODE = RX, so the radio is back in RX with the
// TX FIFO empty.
static radio_err_t wait_tx_end() {
  uint32_t t0 = micros();
  for (;;) {
    uint8_t s = marcstate();
    if (s == MARC_RX && tx_bytes() == 0) return RADIO_OK;
    if (s == MARC_TXFIFO_UNDERFLOW || micros() - t0 > TX_END_TIMEOUT_US) return RADIO_ERR_TX;
  }
}

// ---------------------------------------------------------------------------
// Public API

radio_err_t radio_init() {
  if (!mutex) mutex = xSemaphoreCreateRecursiveMutex();
  if (!eop_sem) eop_sem = xSemaphoreCreateBinary();
  Lock lock;

  detachInterrupt(digitalPinToInterrupt(RADIO_PIN_GDO2));  // The self-test toggles GDO2

  pinMode(RADIO_PIN_CS, OUTPUT);
  digitalWrite(RADIO_PIN_CS, HIGH);
  pinMode(RADIO_PIN_GDO2, INPUT);
  pinMode(RADIO_PIN_GDO0, INPUT);
  SPI.begin(RADIO_PIN_SCK, RADIO_PIN_MISO, RADIO_PIN_MOSI, -1);  // CSn driven by hand
  ready_timeout = false;

  radio_err_t err = selftest();
  if (err != RADIO_OK) return err;

  int bad = configure();
  if (bad) {
    LOG("FAIL: %d configuration register(s) did not read back", bad);
    return RADIO_ERR_CONFIG;
  }

  strobe(CC1101_SIDLE);
  if (ready_timeout) return RADIO_ERR_NO_RESPONSE;
  attachInterrupt(digitalPinToInterrupt(RADIO_PIN_GDO2), gdo2_isr, FALLING);
  LOG("ready: 433.92 MHz GFSK 250 kBaud, +10 dBm, %s",
      radio_state_str(read_status_stable(CC1101_MARCSTATE) & 0x1F));
  return RADIO_OK;
}

radio_err_t radio_health(radio_health_t *h) {
  radio_health_t local;
  if (!h) h = &local;
  memset(h, 0, sizeof(*h));
  if (!mutex) return h->err = RADIO_ERR_NO_RESPONSE;  // radio_init() not called
  Lock lock;

  ready_timeout = false;
  if (!begin_access()) return h->err = RADIO_ERR_NO_RESPONSE;
  end_access();

  if (check_id(&h->partnum, &h->version) != RADIO_OK) return h->err = RADIO_ERR_ID;

  for (size_t t = 0; t < N_TABLES; t++) {
    for (size_t i = 0; i < tables[t].n; i++) {
      uint8_t addr = tables[t].regs[i][0], want = tables[t].regs[i][1];
      if (changes_on_calibration(addr)) continue;
      uint8_t v = read_reg(addr);
      if (v != want) {
        if (h->mismatches++ == 0) {
          h->bad_addr = addr;
          h->bad_expected = want;
          h->bad_read = v;
        }
      }
    }
  }
  uint8_t pa = read_reg(CC1101_PATABLE);  // Index is 0 after CSn goes high
  if (pa != PA_SETTING) {
    if (h->mismatches++ == 0) {
      h->bad_addr = CC1101_PATABLE;
      h->bad_expected = PA_SETTING;
      h->bad_read = pa;
    }
  }

  h->marcstate = read_status_stable(CC1101_MARCSTATE) & 0x1F;

  if (ready_timeout) return h->err = RADIO_ERR_NO_RESPONSE;
  if (h->mismatches) return h->err = RADIO_ERR_CONFIG;
  if (h->marcstate == MARC_RXFIFO_OVERFLOW || h->marcstate == MARC_TXFIFO_UNDERFLOW) {
    return h->err = RADIO_ERR_STATE;
  }
  return h->err = RADIO_OK;
}

void radio_listen() {
  if (!mutex) return;
  Lock lock;
  listen_locked();
}

bool radio_receive(radio_frame_t *f, uint32_t timeout_ms) {
  if (!eop_sem) {
    delay(timeout_ms);
    return false;
  }
  if (xSemaphoreTake(eop_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) return false;

  Lock lock;
  uint8_t buf[64];
  bool ok = false;

  // GDO2 has fallen: end of packet (or overflow, or packet discarded). Reading only
  // now avoids the RX FIFO erratum. FIFO: length, payload[length], RSSI, LQI | CRC_OK.
  uint8_t n = read_status_stable(CC1101_RXBYTES);
  if (!(n & 0x80) && (n & 0x7F) >= 4) {
    n &= 0x7F;
    read_burst(CC1101_RXFIFO, buf, n);
    uint8_t len = buf[0];
    if (len >= 1 && len <= RADIO_MAX_FRAME && len + 3 == n && (buf[len + 2] & 0x80)) {
      f->len = len;
      memcpy(f->data, buf + 1, len);
      // RSSI: two's complement, 0.5 dB steps, offset 74 dB at 433 MHz (as rx_main.c)
      f->rssi_dbm = (int16_t)(int8_t)buf[len + 1] / 2 - 74;
      f->lqi = buf[len + 2] & 0x7F;
      ok = true;
    }
  }
  listen_locked();
  return ok;
}

radio_err_t radio_send(const uint8_t *data, uint8_t len, uint32_t wake_ms, bool cca) {
  if (!mutex) return RADIO_ERR_NO_RESPONSE;
  if (len == 0 || len > RADIO_MAX_FRAME) return RADIO_ERR_ARG;
  Lock lock;

  uint8_t buf[RADIO_MAX_FRAME + 1];
  buf[0] = len;
  memcpy(buf + 1, data, len);

  if (!cca) {
    strobe(CC1101_SIDLE);  // STX from IDLE transmits without channel assessment
    wait_marcstate(MARC_IDLE, STATE_TIMEOUT_US);
  } else if (marcstate() != MARC_RX) {
    listen_locked();       // CCA needs RX, and a valid RSSI
    wait_marcstate(MARC_RX, STATE_TIMEOUT_US);
    delayMicroseconds(500);
  }

  // Short frame: data first, so the radio sends the normal preamble then the frame.
  // Wake-up: STX with the FIFO empty; after calibration the modulator sends preamble
  // until the first byte is written (datasheet Section 15.2; as modem_main.c).
  if (!wake_ms) write_burst(CC1101_TXFIFO, buf, len + 1);
  strobe(CC1101_STX);
  radio_err_t err = wait_tx_start(cca, wake_ms != 0);

  if (err == RADIO_OK && wake_ms) {
    if (read_reg(CC1101_FSCAL1) == 0x3F) {  // Calibration found no PLL lock (Section 22.1)
      LOG("TX: PLL not locked");
      err = RADIO_ERR_TX;
    } else {
      vTaskDelay(pdMS_TO_TICKS(wake_ms));
      write_burst(CC1101_TXFIFO, buf, len + 1);  // First byte ends the preamble
    }
  }
  if (err == RADIO_OK) err = wait_tx_end();

  if (err == RADIO_OK) {
    xSemaphoreTake(eop_sem, 0);  // GDO2 also falls at the end of our own frame
  } else {
    if (err == RADIO_ERR_TX) LOG("TX failed, state %s", radio_state_str(marcstate()));
    listen_locked();
  }
  return err;
}

const char *radio_err_str(radio_err_t err) {
  switch (err) {
    case RADIO_OK: return "ok";
    case RADIO_ERR_NO_RESPONSE: return "no response";
    case RADIO_ERR_ID: return "wrong chip ID";
    case RADIO_ERR_SPI: return "SPI read-back failed";
    case RADIO_ERR_CSN: return "CSn fault";
    case RADIO_ERR_GDO: return "GDO line fault";
    case RADIO_ERR_CONFIG: return "configuration lost";
    case RADIO_ERR_STATE: return "FIFO error state";
    case RADIO_ERR_CHANNEL_BUSY: return "channel busy";
    case RADIO_ERR_TX: return "transmit failed";
    case RADIO_ERR_ARG: return "bad frame length";
  }
  return "?";
}

const char *radio_state_str(uint8_t marcstate) {
  static const char *const names[] = {
    "SLEEP", "IDLE", "XOFF", "VCOON_MC", "REGON_MC", "MANCAL", "VCOON", "REGON",
    "STARTCAL", "BWBOOST", "FS_LOCK", "IFADCON", "ENDCAL", "RX", "RX_END", "RX_RST",
    "TXRX_SWITCH", "RXFIFO_OVERFLOW", "FSTXON", "TX", "TX_END", "RXTX_SWITCH",
    "TXFIFO_UNDERFLOW",
  };
  return marcstate < sizeof names / sizeof names[0] ? names[marcstate] : "?";
}
