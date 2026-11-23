"""Run production C functions with fault-injected peripherals (Python 3 + cc).

The MCU headers cannot run on a host. Extract the functions verbatim, replace
only their hardware dependencies, and compile the resulting test translation
units in a temporary directory. Run: python3 tests/host_regressions.py
"""
from pathlib import Path
import re
import subprocess
import tempfile

SRC = Path(__file__).resolve().parents[1] / "V11_BMS" / "src"


def function(file, name):
    source = (SRC / file).read_text()
    match = re.search(r"^(?!\s*\*)[\w *]+\b" + name + r"\([^;\n]*?\)\n\{", source, re.M)
    assert match, name
    depth = 1
    end = match.end()
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end]


HEADER = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "config.h"
'''

CACHE = r'''
typedef uint32_t sw_timer;
static uint32_t now = 1;          // fake 1ms tick, starts at 1 like the real one
static void sw_timer_start(sw_timer *t) { *t = now; }
static void sw_timer_stop(sw_timer *t) { *t = 0; }
static bool sw_timer_is_started(sw_timer *t) { return *t != 0; }
static sw_timer sw_timer_get_elapsed_time(sw_timer *t) {  // as sw_timer.c, wrap quirk included
  if (*t == 0) return 0;
  uint32_t d = now - *t;
  if (now < *t) --d;
  return d;
}
#define BQ7693_CELL_REUSE_MS   200u
#define BQ7693_CELL_MAX_AGE_MS 5000u
static uint16_t bq7693_cell_voltages[7], bq7693_cached_cells[7], bq7693_cached_pack_mv;
static bool bq7693_configured = true;
static sw_timer bq7693_cells_time;
static int read_count, fail_read = -1, zero_raw;
#define VC1_HI_BYTE 12
static bool bq7693_read_register(int addr, size_t len, uint8_t *out) {
  (void)len;
  int n = read_count++;
  if (n == fail_read) return false;
  if (zero_raw) { out[0] = 0; out[1] = 0; return true; }
  out[0] = 15; out[1] = addr;
  return true;
}
static uint16_t bq7693_vc_to_mv(uint16_t raw) { return raw; }
const uint16_t *bq7693_get_cell_voltages(bool fresh);
void bq7693_cells_mark_stale(void);
'''
CACHE_MAIN = r'''
int main(void) {
  assert(bq7693_get_cached_cell_voltages() == NULL);
  assert(bq7693_get_cached_pack_voltage() == -1);

  zero_raw = 1;                 // ADC not converted: all raw 0 is never cached
  bq7693_get_cell_voltages(true);    // at now=1: the backdated stamp wraps
  assert(bq7693_get_cached_cell_voltages() == NULL);
  bq7693_get_cell_voltages(false);   // ...nor reused
  assert(read_count == 14);
  zero_raw = 0;

  fail_read = read_count + 2;   // incomplete read is never cached
  bq7693_get_cell_voltages(true);
  assert(bq7693_get_cached_cell_voltages() == NULL);
  fail_read = -1;
  bq7693_get_cell_voltages(true);
  uint16_t expected[7];
  memcpy(expected, bq7693_get_cached_cell_voltages(), sizeof expected);
  int before = read_count, sum = 0;
  for (int i = 0; i < 7; ++i) sum += expected[i];
  assert(bq7693_get_cached_pack_voltage() == sum);
  assert(read_count == before); // telemetry performs no I2C

  // reuse window: fresh=false skips the bus, fresh=true never does
  now += BQ7693_CELL_REUSE_MS - 1;
  const uint16_t *reused = bq7693_get_cell_voltages(false);
  assert(read_count == before);
  assert(reused == bq7693_get_cached_cell_voltages());   // the snapshot itself
  assert(memcmp(expected, reused, sizeof expected) == 0);
  bq7693_get_cell_voltages(true);
  assert(read_count == before + 7);
  now += BQ7693_CELL_REUSE_MS;
  bq7693_get_cell_voltages(false);
  assert(read_count == before + 14);

  // failed read: safety sees 0mV, telemetry keeps the last good snapshot,
  // and the next fresh=false read goes to the bus instead of reusing it
  fail_read = read_count + 3;
  bq7693_get_cell_voltages(true);
  assert(bq7693_cell_voltages[3] == 0);
  assert(memcmp(expected, bq7693_get_cached_cell_voltages(), sizeof expected) == 0);
  fail_read = -1;
  before = read_count;
  bq7693_refresh_cells_if_stale();   // the failed read still paces the retry
  assert(read_count == before);
  bq7693_get_cell_voltages(false);
  assert(read_count == before + 7);

  // stale refresh, paced from the last attempt (even a failed one)
  before = read_count;
  bq7693_refresh_cells_if_stale();
  assert(read_count == before);
  now += BQ7693_CELL_MAX_AGE_MS - 1;
  bq7693_refresh_cells_if_stale();
  assert(read_count == before);
  now += 1;
  bq7693_refresh_cells_if_stale();
  assert(read_count == before + 7);

  // failed read at now == BQ7693_CELL_REUSE_MS + 1: backdated stamp must not
  // land on 0 ("stopped"), which would drop retry pacing.
  now = BQ7693_CELL_REUSE_MS + 1u;
  fail_read = read_count + 1;
  bq7693_get_cell_voltages(true);
  fail_read = -1;
  before = read_count;
  assert(bq7693_cells_time != 0u);
  bq7693_refresh_cells_if_stale();
  assert(read_count == before);
  bq7693_get_cell_voltages(false);
  assert(read_count == before + 7);

  // after standby the snapshot counts as old for both paths, values kept
  bq7693_cells_mark_stale();
  assert(bq7693_get_cached_cell_voltages() != NULL);
  bq7693_get_cell_voltages(false);
  assert(read_count == before + 14);
  bq7693_cells_mark_stale();
  bq7693_refresh_cells_if_stale();
  assert(read_count == before + 21);
}
'''

TEMPERATURE = r'''
#define NTC_INVALID_TEMPERATURE INT16_MIN
#define BMS_ADC_CH_TC2 1
static int16_t pack_temperature, pack_temperature_2;
static int16_t tc1[3], tc2[3];
static int at1, at2;
static int16_t bms_read_temperature(void) { return tc1[at1++]; }
static uint16_t adc_convert_channel(int ch) { (void)ch; return (uint16_t)tc2[at2++]; }
static int16_t NTC_ADC2Temperature(uint16_t raw) { return (int16_t)raw; }
static void wdt_reset_count(void) {}
'''
TEMPERATURE_MAIN = r'''
int main(void) {
  tc1[0] = INT16_MIN; tc1[1] = 250;
  tc2[0] = tc2[1] = 270;
  assert(bms_sample_temperatures());
  assert(at1 == 2 && at2 == 1 && pack_temperature == 250 && pack_temperature_2 == 270);
  at1 = at2 = 0;
  for (int i = 0; i < 3; ++i) tc1[i] = tc2[i] = INT16_MIN;
  assert(!bms_sample_temperatures());
  assert(at1 == 3);
  at1 = at2 = 0; tc1[0] = -300; tc2[0] = 800;
  assert(bms_sample_temperatures());
  assert(at1 == 1 && pack_temperature_2 == 800); // no debounce of real temperatures
  at1 = at2 = 0; tc1[0] = INT16_MIN; tc1[1] = 250;
  tc2[0] = 500; tc2[1] = 250;
  assert(bms_sample_temperatures()); // recovered ADC must not hide valid heat
  assert(at1 == 2 && at2 == 1 && pack_temperature_2 == 500);
}
'''

SOC = r'''
static int bms_error;
#define BMS_ERR_PACK_DISCHARGED 5
#define BMS_ERR_UNDERVOLTAGE 6
static struct { int32_t current_charge_level, total_pack_capacity; } eeprom_data;
'''
SOC_MAIN = r'''
int main(void) {
  for (int32_t cap = 1200000; cap <= (int32_t)PACK_CAPACITY_UPPER_BOUND_UAH; cap += 101003) {
    eeprom_data.total_pack_capacity = cap;
    for (int32_t level = 0; level <= cap + 10000; level += 997) {
      eeprom_data.current_charge_level = level;
      uint32_t expected = (uint64_t)level * 10000 / cap;
      if (expected > 10000) expected = 10000;
      if (expected < 100) expected = 100;
      assert(bms_get_soc_x100() == expected);
    }
  }
  bms_error = BMS_ERR_UNDERVOLTAGE;
  assert(bms_get_soc_x100() == 0);
}
'''

EEPROM = r'''
#define EEPROM_PAGE_SIZE 60
#define EEPROM_MAGIC 0x424D5302u
#define STATUS_OK 0
enum eeprom_write_result { EEPROM_WRITE_FAILED=-1, EEPROM_UNCHANGED, EEPROM_WRITTEN };
struct eeprom_data {
  uint32_t magic;
  int32_t total_pack_capacity, current_charge_level;
  uint32_t full_discharge_seen, idle_wakes, crc32;
};
static volatile struct eeprom_data eeprom_data;
static struct eeprom_data eeprom_shadow;
static bool eeprom_ok, eeprom_shadow_valid, eeprom_data_valid;
static uint8_t flash[EEPROM_PAGE_SIZE], pending[EEPROM_PAGE_SIZE];
static int writes, corrupt_commits;
static uint32_t calc_crc32(const uint8_t *data, size_t len) {
  uint32_t hash=0; while (len--) hash = hash * 33u + *data++; return hash;
}
static int eeprom_emulator_read_page(int page, uint8_t *out) {
  (void)page; memcpy(out, flash, sizeof flash); return STATUS_OK;
}
static int eeprom_emulator_write_page(int page, const uint8_t *in) {
  (void)page; writes++; memcpy(pending, in, sizeof pending); return STATUS_OK;
}
static int eeprom_emulator_commit_page_buffer(void) {
  memcpy(flash, pending, sizeof flash);
  if (corrupt_commits > 0) { flash[4] ^= 1; corrupt_commits--; }
  return STATUS_OK; // match ASF: failure may be invisible in the status
}
'''
EEPROM_MAIN = r'''
int main(void) {
  eeprom_data.magic = EEPROM_MAGIC;
  eeprom_data.total_pack_capacity = 2000000;
  eeprom_data.current_charge_level = 2200000; // upward learning must survive reboot
  eeprom_data.full_discharge_seen = 1;
  eeprom_data.idle_wakes = STORAGE_IDLE_WAKES + 10;
  eeprom_data_valid = true;
  corrupt_commits = 1;
  assert(eeprom_write() == EEPROM_WRITTEN && writes == 2);
  assert(eeprom_read() == 0);
  assert(eeprom_data.total_pack_capacity == 2000000);
  assert(eeprom_data.current_charge_level == 2200000);
  assert(eeprom_data.idle_wakes == STORAGE_IDLE_WAKES);
  assert(eeprom_write() == EEPROM_WRITTEN); // normalization reaches flash
  int before = writes;
  assert(eeprom_write() == EEPROM_UNCHANGED && writes == before);
  eeprom_data.current_charge_level += 100000;
  corrupt_commits = 3;
  assert(eeprom_write() == EEPROM_WRITE_FAILED && writes == before + 3);
  assert(!eeprom_ok && !eeprom_shadow_valid);
}
'''

NOFLOW = r'''
#undef SERIAL_DEBUG
#define SERIAL_DEBUG 0
#define PIN_PA01 1
#define BMS_SLEEP 8
#define BMS_ERR_I2C_FAIL 9
static bool current_flowing, taper_complete, healthy = true, storage;
static unsigned noflow_near_full_windows, noflow_low_samples;
static unsigned now = 1, noflow_timeout = 1;
static uint16_t voltages[7];
static int bms_state, fault, fet_off, balance_off;
static void sw_timer_start(unsigned *t) { *t = now; }
static bool sw_timer_is_elapsed(unsigned *t, unsigned timeout) {
  if (!*t || now - *t >= timeout) { *t=0; return true; } return false;
}
static void bq7693_comm_clear_error(void) {}
static uint16_t *bq7693_get_cell_voltages(bool fresh) { (void)fresh; return voltages; }
static bool bq7693_comm_healthy(void) { return healthy; }
static bool bms_in_storage_mode(void) { return storage; }
static void port_pin_set_output_level(int pin, bool on) { (void)pin; assert(!on); }
static void bms_fet_off(bool charge) {
  assert(charge); port_pin_set_output_level(ENABLE_CHARGE_PIN, false); fet_off++;
}
static void bms_balance_stop(void) { balance_off++; }
static void bms_force_fault(int code) { fault=code; }
static void leds_off(void) {}
static void serial_debug_send_message(const char *s) { (void)s; }
'''
NOFLOW_MAIN = r'''
static void reset(void) {
  now=1; noflow_timeout=1;
  bms_state=fault=fet_off=balance_off=0;
  noflow_near_full_windows=noflow_low_samples=0;
  taper_complete=current_flowing=storage=false; healthy=true;
  for (int i=0; i<7; ++i) voltages[i]=CELL_FULL_CHARGE_RELEASE_VOLTAGE;
}
int main(void) {
  reset(); now += CHARGE_NO_CURRENT_TIMEOUT_MS;
  healthy=false;
  for (int i=0; i<7; ++i) voltages[i]=0;
  noflow_step();
  assert(fault == BMS_ERR_I2C_FAIL && bms_state != BMS_SLEEP);
  assert(fet_off && balance_off);
  reset();
  for (int i=0; i<3; ++i) {
    now += CHARGE_NO_CURRENT_TIMEOUT_MS; noflow_step();
    assert(taper_complete == (i == 2));
  }
  assert(!fault && bms_state != BMS_SLEEP);
  reset(); now += CHARGE_NO_CURRENT_TIMEOUT_MS;
  for (int i=0; i<7; ++i) voltages[i]=3800;
  noflow_step(); assert(!bms_state);
  now+=50; noflow_step(); assert(!bms_state);
  now+=50; noflow_step(); assert(bms_state == BMS_SLEEP);
  reset(); now+=CHARGE_NO_CURRENT_TIMEOUT_MS; noflow_step();
  current_flowing=true; now+=50; noflow_step();
  assert(noflow_near_full_windows == 0);
  reset(); storage=true;
  for (int i=0; i<7; ++i) voltages[i]=CELL_STORAGE_RELEASE_VOLTAGE;
  for (int i=0; i<3; ++i) { now+=CHARGE_NO_CURRENT_TIMEOUT_MS; noflow_step(); }
  assert(taper_complete);
}
'''


def noflow_function():
    source = function("bms.c", "bms_handle_charging")
    start = source.index("     if (current_flowing)\n")
    end = source.index("     if (current_flowing != current_flowing_prev)", start)
    return "static void noflow_step(void) {\n" + source[start:end] + "}\n"


def empty_function():
    source = function("bms.c", "bms_handle_fault")
    start = source.index("  if (bms_error == BMS_ERR_PACK_DISCHARGED")
    end = source.index("\n  /*\n   * Commit here", start)
    return "static void qualify_empty(void) {\n" + source[start:end] + "}\n"


EMPTY = r'''
#define BMS_ERR_PACK_DISCHARGED 5
#define BMS_ERR_UNDERVOLTAGE 6
static int bms_error=BMS_ERR_UNDERVOLTAGE, cc_uah_remainder_q15;
static struct { int32_t current_charge_level; unsigned full_discharge_seen; } eeprom_data;
static uint16_t cells[7];
static bool healthy=true;
static void sw_timer_delay_ms(int ms) { assert(ms == 1000); }
static void bq7693_comm_clear_error(void) {}
static uint16_t *bq7693_get_cell_voltages(bool fresh) { (void)fresh; return cells; }
static bool bq7693_comm_healthy(void) { return healthy; }
'''
EMPTY_MAIN = r'''
static void reset(void) {
  for (int i=0; i<7; ++i) cells[i]=3600;
  healthy=true;
  eeprom_data.current_charge_level=1234567;
  eeprom_data.full_discharge_seen=1;
  cc_uah_remainder_q15=123;
}
int main(void) {
  reset(); qualify_empty();
  assert(!eeprom_data.full_discharge_seen && eeprom_data.current_charge_level==1234567);
  reset(); cells[0]=CELL_LOWEST_DISCHARGE_VOLTAGE-1; qualify_empty();
  assert(eeprom_data.full_discharge_seen && !eeprom_data.current_charge_level && !cc_uah_remainder_q15);
  reset(); cells[0]=CELL_LOWEST_DISCHARGE_VOLTAGE-1; cells[1]=0; qualify_empty();
  assert(!eeprom_data.full_discharge_seen && eeprom_data.current_charge_level==1234567);
  reset(); healthy=false; qualify_empty();
  assert(!eeprom_data.full_discharge_seen && eeprom_data.current_charge_level==1234567);
}
'''


LOGGING = r'''
#include "tiny_printf.h"
#include <stdio.h>
#define DEBUG_MSG_BUFFER_SIZE 128
static char queued[DEBUG_MSG_BUFFER_SIZE];
static unsigned messages;
static uint16_t diagnostic_cells[7] = {4100, 4101, 4102, 4103, 4104, 4105, 4106};
static bool cells_available = true;
static struct { long current_charge_level; } eeprom_data;
static const uint16_t *bq7693_get_cached_cell_voltages(void) {
  return cells_available ? diagnostic_cells : NULL;
}
static int bq7693_get_cached_pack_voltage(void) {
  int sum=0;
  for (int i=0; i<7; ++i) sum+=diagnostic_cells[i];
  return sum;
}
static void serial_debug_send_message(const char *message) {
  assert(strlen(message) < sizeof queued);
  strcpy(queued, message);
  messages++;
}
'''
LOGGING_MAIN = r'''
int main(void) {
  serial_debug_printf("%s %ld %u %02X %%\r\n", "state", -12345L, 678u, 10u);
  assert(strcmp(queued, "state -12345 678 0A %\r\n") == 0 && messages == 1);
  char long_message[256]; memset(long_message, 'x', sizeof long_message - 1);
  long_message[255] = 0;
  serial_debug_printf("%s", long_message);
  assert(strlen(queued) == 127 && messages == 2);
  serial_debug_printf("next");
  assert(strcmp(queued, "next") == 0 && messages == 3);
  serial_debug_send_cell_voltages();
  assert(strcmp(queued, "V: 4100 4101 4102 4103 4104 4105 4106 mV P: 28721 mV (cached)\r\n") == 0);
  for (int i=0; i<7; ++i) diagnostic_cells[i] = UINT16_MAX;
  serial_debug_send_cell_voltages();
  assert(strcmp(queued, "V: 65535 65535 65535 65535 65535 65535 65535 mV P: 458745 mV (cached)\r\n") == 0);
  cells_available = false;
  serial_debug_send_cell_voltages();
  assert(strcmp(queued, "V: unavailable\r\n") == 0);
  eeprom_data.current_charge_level = 4000000;
  serial_debug_send_pack_capacity();
  assert(strcmp(queued, "C: 4000 mAh\r\n") == 0);
}
'''

FAULT = r'''
enum BMS_STATE { BMS_INIT, BMS_IDLE, BMS_FAULT = 7, BMS_SLEEP = 8 };
enum BMS_ERROR_CODE {
  BMS_ERR_NONE = 0,
  BMS_ERR_PACK_OVERTEMP = 2,
  BMS_ERR_SHORTCIRCUIT = 4,
  BMS_ERR_I2C_FAIL = 9,
  BMS_ERR_EEPROM_FAIL = 12,
};
static volatile enum BMS_STATE bms_state = BMS_IDLE;
static volatile enum BMS_ERROR_CODE bms_error = BMS_ERR_NONE;
static volatile bool bms_fault_requested = false;
static void system_interrupt_enter_critical_section(void) {}
static void system_interrupt_leave_critical_section(void) {}
'''
FAULT_MAIN = r'''
int main(void) {
  bms_force_fault(BMS_ERR_EEPROM_FAIL);
  assert(bms_state == BMS_FAULT && bms_error == BMS_ERR_EEPROM_FAIL && bms_fault_requested);
  bms_fault_requested = false; // simulates bms_handle_fault() entry
  bms_force_fault(BMS_ERR_I2C_FAIL); // secondary I2C failure must not downgrade EEPROM_FAIL
  assert(bms_error == BMS_ERR_EEPROM_FAIL && bms_fault_requested);
  bms_leave_fault(BMS_SLEEP, false);
  assert(bms_state == BMS_SLEEP && !bms_fault_requested && bms_error == BMS_ERR_EEPROM_FAIL);

  bms_state = BMS_IDLE; bms_error = BMS_ERR_NONE; bms_fault_requested = false;
  bms_force_fault(BMS_ERR_PACK_OVERTEMP);
  assert(bms_error_is_recoverable(bms_error));
  bms_fault_requested = false;
  bms_force_fault(BMS_ERR_I2C_FAIL); // escalation must flip recoverability
  assert(bms_error == BMS_ERR_I2C_FAIL && !bms_error_is_recoverable(bms_error));
  bms_leave_fault(BMS_IDLE, true);
  assert(bms_state == BMS_IDLE && !bms_fault_requested && bms_error == BMS_ERR_NONE);
}
'''

TRIGGER_V12 = r'''
#undef TRIGGER_TOGGLE_MODE
#define TRIGGER_TOGGLE_MODE 1
#define BMS_PRINT(...) do {} while (0)
typedef uint32_t sw_timer;
static uint32_t now = 1;
static void sw_timer_start(sw_timer *t) { *t = now; }
static bool sw_timer_is_elapsed(sw_timer *t, uint32_t timeout) {
  if (!*t || now - *t >= timeout) { *t = 0; return true; } return false;
}
enum { DIO_CHARGER_CONNECTED, DIO_TRIGGER_PRESSED };
static bool vac_conn, chg_conn, trig_lvl;
static bool dsn_prot_get_vacuum_connected(void) { return vac_conn; }
static uint8_t dio_read(int ch) { return (ch == DIO_CHARGER_CONNECTED) ? chg_conn : trig_lvl; }
static bool bms_trigger_latched = false;
static sw_timer bms_trigger_latch_timer = 0;
static uint8_t bms_trigger_prev_level = 0;
static bool bms_trigger_was_long = false;
'''
TRIGGER_V12_MAIN = r'''
int main(void) {
  // Disconnected: physical press must report active (fault dismiss / idle LED) without latching
  vac_conn = false; chg_conn = false; trig_lvl = false;
  assert(!bms_trigger_active());
  trig_lvl = true;
  assert(bms_trigger_active());
  assert(!bms_trigger_latched);
  // Connecting while trigger is still held must not synthesize a toggle
  vac_conn = true;
  assert(!bms_trigger_active());
  // Release then press latches on
  trig_lvl = false;
  assert(!bms_trigger_active());
  trig_lvl = true;
  assert(bms_trigger_active());
  // Docking drops latch; physical press still reports active
  chg_conn = true;
  assert(bms_trigger_active() && !bms_trigger_latched);
  trig_lvl = false;
  assert(!bms_trigger_active());
  // Undocking stays off until a fresh press
  chg_conn = false;
  assert(!bms_trigger_active());
  trig_lvl = true;
  assert(bms_trigger_active());
  // Holding past TRIGGER_HOLD_MS clears the latch
  now += TRIGGER_HOLD_MS;
  assert(!bms_trigger_active());
}
'''

FRAME_STUFF = r'''
#define FRAME_DELIM          0x12
#define STUFF_ESCAPE         0xDB
#define STUFF_DELIM_REPLACE  0xDE
#define STUFF_ESCAPE_REPLACE 0xDD
'''
FRAME_STUFF_MAIN = r'''
int main(void) {
  uint8_t buf[160];
  // 131 bytes all needing stuffing: 1 + 131 + 131 + 1 = 264 (wraps uint8_t to 8)
  memset(buf, FRAME_DELIM, 131);
  assert(frame_stuff(buf, 131, sizeof buf) == 0);
  // Normal frame with both escaped bytes
  buf[0] = 0x01; buf[1] = FRAME_DELIM; buf[2] = STUFF_ESCAPE; buf[3] = 0x02;
  uint8_t n = frame_stuff(buf, 4, sizeof buf);
  assert(n == 8);
  assert(buf[0] == FRAME_DELIM && buf[1] == 0x01 && buf[2] == STUFF_ESCAPE && buf[3] == STUFF_DELIM_REPLACE);
  assert(buf[4] == STUFF_ESCAPE && buf[5] == STUFF_ESCAPE_REPLACE && buf[6] == 0x02 && buf[7] == FRAME_DELIM);
}
'''


def main():
    suites = {
        "cache": (CACHE, [function("bq7693.c", name) for name in
                            ("bq7693_stamp_younger_than",
                             "bq7693_get_cell_voltages", "bq7693_get_cached_cell_voltages",
                             "bq7693_get_cached_pack_voltage", "bq7693_refresh_cells_if_stale",
                             "bq7693_cells_mark_stale")], CACHE_MAIN),
        "temperature": (TEMPERATURE, [function("bms.c", "bms_sample_temperatures")], TEMPERATURE_MAIN),
        "soc": (SOC, [function("bms.c", "bms_get_soc_x100")], SOC_MAIN),
        "eeprom": (EEPROM, [function("eeprom_handler.c", name) for name in
                              ("eeprom_read", "eeprom_write")], EEPROM_MAIN),
        "noflow": (NOFLOW, [function("bms.c", "bms_stop_charging"), noflow_function()], NOFLOW_MAIN),
        "empty_learning": (EMPTY, [empty_function()], EMPTY_MAIN),
        "logging": (LOGGING, [(SRC / "tiny_printf.c").read_text(),
                               *[function("serial_debug.c", name) for name in
                                 ("serial_debug_printf", "serial_debug_send_cell_voltages",
                                  "serial_debug_send_pack_capacity")]], LOGGING_MAIN),
        "fault": (FAULT, [function("bms.c", name) for name in
                          ("bms_force_fault", "bms_error_is_recoverable", "bms_leave_fault")], FAULT_MAIN),
        "trigger_v12": (TRIGGER_V12, [function("bms.c", name) for name in
                                      ("bms_trigger_latch_set", "bms_trigger_latch_clear",
                                       "bms_trigger_latch_expire", "bms_trigger_active")], TRIGGER_V12_MAIN),
        "frame_stuff": (FRAME_STUFF, [function("dsn_protocol.c", "frame_stuff")], FRAME_STUFF_MAIN),
    }
    with tempfile.TemporaryDirectory() as directory:
        for name, (stubs, functions, assertions) in suites.items():
            source = Path(directory) / (name + ".c")
            executable = Path(directory) / name
            source.write_text(HEADER + stubs + "\n".join(functions) + assertions)
            subprocess.run(["cc", "-std=c99", "-Wall", "-Wextra", "-Werror",
                            "-I", str(SRC), str(source), "-o", str(executable)], check=True)
            subprocess.run([str(executable)], check=True)
            print(name + ": PASS", flush=True)


if __name__ == "__main__":
    main()
