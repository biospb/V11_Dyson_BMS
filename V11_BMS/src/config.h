/*
 * config.h
 *
 * Author :  David Pye
 *  Contact: davidmpye@gmail.com
 *  License: GNU GPL v3 or later
 */ 

#ifndef CONFIG_H_
#define CONFIG_H_

// Shown on the cleaner's display as "BMS version" (filter out + hold the display
// button). Max 21 characters - the protocol field is 22 bytes (see dsn_protocol.c).
#define FIRMWARE_VERSION_STR                "Kerekes Lorand PFA"

// Pin definitions
#define LED_ERR_RIGHT                       PIN_PA00
#define LED_ERR_LEFT                        PIN_PA19

//Battery charge/discharge indicators

//- seems to go to Q3 on the charger inlet side of things, push it high to accept a charge
#define ENABLE_CHARGE_PIN                   PIN_PA01 // For V15 & V11 charging confirmed

//PA28 appears to be ALERT pin from the BQ7693
#define BQ7693_ALERT_PIN                    PIN_PA28

 //NB Goes high when trigger pulled, but don't have it pulled up or down..
#define TRIGGER_PRESSED_PIN                 PIN_PA04
//Goes high when charger plugged in.
#define CHARGER_CONNECTED_PIN               PIN_PA06
#define MODE_BUTTON_PIN                     PIN_PA09
#define MODE_BUTTON_PULLUP_ENABLE_PIN       PIN_PA18
#define PRECHARGE_PIN                       PIN_PA24

// PA25 has no known function. The original firmware drove it high, and the
// port left that commented out in pins_init() - so on a board whose charge
// path needs it, charging is commanded, the AFE reports CHG_ON set and no
// fault, and still not a milliamp moves.
//
// Set to 1 to drive it high and find out. Off by default because it is a
// guess: if something external drives PA25 low, turning it into a high output
// puts the two in contention. Measure the pin first if you can - a pin that
// already sits at a defined level is being driven by something, and driving it
// from here is then not a free experiment.
#define UNKNOWN_PA25_DRIVE_HIGH             0

// Point the BQ7693 TS1/TS2 inputs at the external thermistors (TEMP_SEL=1)
// instead of the die temperature sensor.
//
// Off, because it was tried and answered: on this board both TS pins sit at
// the pull-up rail - hundreds of kilohms, i.e. open - so there are no
// thermistors on the AFE at all. The pack's sensors are on MCU ADC pins (PA07
// and PA08); see bms_adc_ch_t. With this at 0 the AFE reports its own die
// temperature, which is at least a real measurement, and nothing in the
// firmware reads either way.
#define BQ_EXT_THERMISTOR_ENABLE            0

// Nominal cell capacity, in mAh. The pack is 7S1P so this is the capacity of a
// single cell, not the sum. Set it to what is actually fitted: it bounds what
// the coulomb counter is allowed to learn, seeds the defaults, clamps the
// runtime estimate, and is reported to the cleaner as the full-charge capacity.
// Original Dyson V11 cells are 3600mAh; repacked cells are often larger.
//
// It does not have to be exact. The gauge learns the real figure on the first
// full discharge-to-charge cycle, anywhere from 30% to 120% of this - so 4000
// covers anything from worn cells up to 4.8Ah ones.
#define PACK_MAX_CAPACITY_MAH               4000
#define PACK_CAPACITY_UPPER_BOUND_UAH       (PACK_MAX_CAPACITY_MAH * 1200ul)  // 120% of nominal, in uAh
#define PACK_CAPACITY_LOWER_BOUND_UAH       (PACK_MAX_CAPACITY_MAH *  300ul)  // 30% of nominal, in uAh
#define CELL_LOWEST_DISCHARGE_VOLTAGE       2500  //mV - wont allow pack to discharge if any cells lower than this
#define CELL_LOWEST_CHARGE_VOLTAGE          2000    //mV - won't try to charge the pack if any cells lower than this
// Below this a cell reading is not a flat cell, it is a broken measurement -
// a severed sense wire, a blown cell tap, or an AFE channel that never
// converted. A real 18650 sitting in a pack does not reach it. Reported as
// BMS_ERR_CELL_FAIL rather than BMS_ERR_PACK_DISCHARGED, which matters
// because the discharged path zeroes the fuel gauge.
#define CELL_IMPLAUSIBLE_VOLTAGE            500     //mV
// Measured UNDER the charge current, so it includes the IR drop across the
// cell - about 19mV at 1A on a healthy pack. 4150 here is therefore roughly
// 4130 at rest, against the 4170 (≈4150 at rest) the original BMS used.
// Cheap trade: a couple of percent of capacity for a slower-aging cell.
#define CELL_FULL_CHARGE_VOLTAGE            4150    //mV
#define CELL_FULL_CHARGE_RELEASE_VOLTAGE    4080    //mV - resume charging below this (70mV hysteresis)

// Storage mode - see bms_in_storage_mode().
//
// A pack that has not been used in weeks is not waiting to be grabbed, it is
// being stored, and holding lithium near full is the one thing that ages it
// for nothing. These are the same two thresholds as above, shifted down: the
// pack is simply not topped up until it has drifted to the release level, and
// then only to the storage level rather than to full.
//
// Nothing is ever discharged to reach them. The pack drifts down on its own
// leakage, which takes months - the point is to stop fighting that drift, not
// to force it.
#define CELL_STORAGE_CHARGE_VOLTAGE         3950    //mV
#define CELL_STORAGE_RELEASE_VOLTAGE        3880    //mV

// How many RTC standby wakes with no use before a docked pack is treated as
// stored. The standby timer runs at RTC_STANDBY_WAKE_TICKS - two days - so
// seven of them is a fortnight untouched.
//
// Any run of the motor clears the count, so a pack in service never reaches
// this and a stored one returns to charging fully the first time it is used.
#define STORAGE_IDLE_WAKES                  7

#define CELL_OVERVOLTAGE_TRIP               4250    //BMS will trip out at this voltage - NB DO NOT set outside of 3150mV - 4700mV or it wont' work! 
#define CELL_UNDERVOLTAGE_TRIP              2450    //BMS will trip out at this voltage - NB DO NOT set outside of 1700mv - 3000mV or it wont' work!

// Rested cell voltage below which a discharge cut-out counts as "pack empty"
// for capacity learning (full_discharge_seen).
//
// The cut-out itself happens UNDER LOAD, at CELL_LOWEST_DISCHARGE_VOLTAGE /
// CELL_UNDERVOLTAGE_TRIP. One second after the FETs open, the cells rebound by
// several hundred millivolts - an empty 18650 rests around 2.8-3.2V - so
// requiring the rested reading to still be under the loaded cut-out meant the
// marker was practically never set, the capacity was never learned and stayed
// at the PACK_MAX_CAPACITY_MAH default, and the runtime estimate was too high.
//
// 3300mV rested is the last few percent of an NMC 18650. A pack with real
// charge left (rested 3.5V and up) would need a loaded sag of over a volt to
// reach the cut-out, so a sag-only trip is still rejected.
#define CELL_EMPTY_RESTED_VOLTAGE           3300    //mV

//18650 cell temperature limits from Molicell datasheet.
#define MAX_PACK_TEMPERATURE                60       //'C - if pack temperature greater than this, no charge/discharge allowed.
// Charge temperature window, with hysteresis. A charge only STARTS (or resumes
// from a fault) below MAX_PACK_CHARGE_START_TEMP, and one already running is
// only stopped at MAX_PACK_CHARGE_TEMP. With a single limit the pack chattered
// between charging and faulting a tenth of a degree either side of it, and
// every fault entry could rewrite the EEPROM. Both are compared against the
// hotter of the two thermistors.
#define MAX_PACK_CHARGE_START_TEMP          40       //'C - no charge starts at or above this
#define MAX_PACK_CHARGE_TEMP                45       //'C - a running charge stops at or above this
#define MIN_PACK_CHARGE_TEMP                0        //'C - if less than this, no charge.
#define MIN_PACK_DISCHARGE_TEMP             -10      //'C - if less than this, no discharge
// Limits disabled, as V15 & V11 have 2xRTDs, now unknown where are assigned, therefore even max temp doesnt work
// Do not charge battery when hot and not supervised! This is for Debug only for V15, battery pack outputs 24V

#define IDLE_TIME                           60 * 30 // Idle time in seconds. Pack will go into SHIP/deep sleep mode if nothing happens in this duration
// Idle timeout when no cleaner is talking to us - a pack sitting on the bench,
// or one just taken off the dock. Much shorter than IDLE_TIME because there is
// nothing to wait for.
//
// Worth knowing while working on a pack: when this expires the BQ7693 goes to
// SHIP, REGOUT drops and the MCU loses power, and the ONLY way back is the
// BOOT pin - the I2C bus is dead along with the regulator, so no amount of
// reflashing or attaching a debugger will reach it. On a board whose wake path
// is damaged that is indistinguishable from a dead pack. Raise this (or set it
// to IDLE_TIME) to keep a pack awake on the bench.
#define IDLE_NO_VACUUM_TIME                 20      // seconds

// Set to 0 to stop the pack ever entering SHIP mode.
//
// SHIP is a one-way trip from the firmware's point of view: it removes REGOUT,
// the MCU loses power, the I2C bus dies with it, and the ONLY way back is the
// BQ7693 BOOT pin. Nothing this firmware does can bring the pack back, and
// neither can a programmer - SWD needs a powered core. On a pack whose wake
// path is damaged, or one being worked on where the button is held down and
// therefore never changes, that is indistinguishable from a dead pack.
//
// With this at 0 bms_handle_sleep() commits the charge level and returns to
// idle instead. The pack then never powers down and will flatten itself given
// enough time - that is the whole reason SHIP exists - so this is a bench
// setting, not a shipping one.
#define SHIP_MODE_ENABLE                    1

// V12: the cleaner's power button has no hardware path to the BQ7693 BOOT pin,
// so a pack in SHIP can only be woken by the charger or by re-inserting it.
// With this at 1 the idle timeout goes to MCU STANDBY instead (AFE kept on,
// FETs off, wake on trigger / charger / mode pin, RTC every 2 days), and SHIP
// is used only when a cell is low or after LIGHT_SLEEP_MAX_RTC_WAKES periods.
#define LIGHT_SLEEP_ENABLE                  1
#define LIGHT_SLEEP_MIN_CELL_MV             3300    // any cell below -> SHIP
#define LIGHT_SLEEP_MAX_RTC_WAKES           7       // x 2 days = 14 days unused -> SHIP
// The press that wakes the pack also starts the motor, if the cleaner connects
// within LIGHT_SLEEP_WAKE_PRESS_MS (TRIGGER_TOGGLE_MODE 1 only).
#define LIGHT_SLEEP_START_ON_WAKE           1
#define LIGHT_SLEEP_WAKE_PRESS_MS           8000ul
// V12 sleep fix 2: resuming from STANDBY left the pack able to light the
// cleaner's display but not run the motor, while re-inserting it always worked.
// With this at 1 a pin wake does what re-insertion does: the cleaner's logic
// supply (precharge) is kept off through the sleep, the MCU restarts through
// NVIC_SystemReset() and comes up exactly as from power-on, and the cleaner
// is held unpowered for LIGHT_SLEEP_WAKE_POWER_CYCLE_MS so it restarts too.
// The waking press is carried across the reset (top of RAM, checked against
// RCAUSE.SYST) and still starts the motor within LIGHT_SLEEP_WAKE_PRESS_MS.
#define LIGHT_SLEEP_RESET_ON_WAKE           1
// V12 sleep fix 5: 0 - the cleaner has already been unpowered for the whole
// sleep (precharge off on entry), so no extra off-time is needed on wake.
// With 0 the precharge is switched on straight after pins_init(), so the
// cleaner boots in parallel with the AFE settle instead of after it, and the
// boot LED animation is skipped on a wake. Was 1000 in sleep fix 2..4.
#define LIGHT_SLEEP_WAKE_POWER_CYCLE_MS     0ul

// 10ms flash of the pack LEDs on every trigger/button press while idle.
// V12 sleep fix 6: off - the stock pack does not flash on a press.
#define PRESS_LED_FLASH                     0

// v1.5 (28.11): the display button cannot wake the pack once the cleaner is
// unpowered in sleep - measured with the v1.4d event log, and v1.1 behaves the
// same. Settings below are back to v1.0 behaviour.
// v1.1: the display (mode) button line, PA09 / EXTINT 9, wakes the pack from
// light sleep on ANY change (rising or falling), in case the button pulls the
// line low. A wake from it only powers the cleaner (display on) - it does NOT
// count as a motor start press; only the trigger / power button does.
#define DISPLAY_BUTTON_WAKE_BOTH_EDGES      0   // v1.5: as v1.0 (rising edge)
#define DISPLAY_BUTTON_WAKE_STARTS_MOTOR    1   // v1.5: as v1.0 (channel 9 counts as a press)
// v1.3: after a display-button wake, keep the cleaner unpowered until the
// button is released (PA09 back at its asleep level for STABLE_MS, at most
// MAX_MS). Powering it while the button was still held left it ignoring the
// trigger until the pack was re-inserted.
// v1.4: 0 again - with the cleaner powered only after release (v1.3) it never
// saw the press, so the display stayed dark. The real cause of v1.1's "trigger
// ignored afterwards" is fixed by DSN_SLEEP_EDGE_WAKE below.
#define DISPLAY_BUTTON_WAIT_RELEASE         0
#define DISPLAY_BUTTON_RELEASE_STABLE_MS    150u
#define DISPLAY_BUTTON_RELEASE_MAX_MS       2000u
// v1.4: after the cleaner reports the motor off, the pack cuts its supply and
// waits in DSN_SLEEP, polling the debounced (50 ms) trigger / mode levels. With
// the cleaner unpowered a press reaches the pack only as a short pulse, which
// that poll misses - until the pack drops into light sleep (20 s) and the EIC
// catches it. So a press in those 20 s was lost (v1.1: display lit, trigger
// ignored; v1.3: second display press ignored). With 1, DSN_SLEEP also checks
// the EIC edge flags of the trigger (4) and display (9) channels, and an edge
// restarts the pack exactly as a light-sleep wake does.
#define DSN_SLEEP_EDGE_WAKE                 0   // v1.5: off, as v1.0
// v1.4d: wake/sleep event log at 0x20000F00 (above _estack, not zeroed by the
// startup code, survives NVIC_SystemReset). Read with J-Link: mem32 0x20000F00 34
#define DIAG_EVENT_LOG                      0   // v1.5: off

// How long BMS_FAULT keeps blinking its error code before giving up and going
// to SHIP mode. Without this the fault state loops forever - which for
// BMS_ERR_PACK_DISCHARGED means an already-empty pack sits there running the
// LEDs and discharging itself further. Long enough to read the blink count.
#define FAULT_DISPLAY_TIME                  60 * 5  // seconds

// How often BMS_FAULT re-evaluates the pack: the discharge check for a
// self-recovering fault off the charger, the charge check whenever the
// charger is attached (charging is the recovery for a flat pack).
#define FAULT_RETRY_MS                      5000

// Fault codes are blinked as a uniform run of pulses, with the pulse LENGTH
// carrying the class and the COUNT carrying the code within that class:
//   short pulses -> self-recovering fault, counts 1..4
//   long pulses  -> needs attention,       counts 1..6
// Keeping every pattern uniform means there is only ever one thing to count,
// and the longest run is six rather than ten.
#define FAULT_BLINK_LONG_MS                 700
#define FAULT_BLINK_SHORT_MS                150
#define FAULT_BLINK_GAP_MS                  350   // between pulses
#define FAULT_BLINK_REPEAT_MS               2500  // before the pattern repeats

// Charge-current supervision, used only to drive the indication - it never
// faults the pack, because a charger that is simply slow to come up is not an
// error and the state machine keeps retrying regardless.
//
// The LSB of the coulomb counter is BQ7693_CC_LSB_MA (8.44mA) and the filtered
// reading dithers by about one LSB with nothing flowing, so the floor has to
// sit well clear of that. A V11 charges at roughly 1A, so this is deliberately
// low: the question being answered is "anything at all?", not "as much as
// expected?".
#define CHARGE_CURRENT_MIN_MA               50
// Grace period after the charge FET is enabled before the current is believed.
// Covers the 500ms time constant of the current filter plus however long the
// charger takes to start delivering. Re-armed on every enable.
#define CHARGE_CURRENT_GRACE_MS             3000
// Half-period of the "commanded but not flowing" blink.
#define CHARGE_NO_CURRENT_LED_MS            500
// Give up and shut the pack down after this long with the charge commanded and
// nothing flowing.
//
// This is the failure that destroyed the cells this firmware was first run on.
// A fuse in the charge path had blown, so the pack could not take charge - but
// it could still see a charger, so it sat on the dock indefinitely, running
// the MCU and the AFE from the cells it was trying to fill, until every one of
// them was at zero. Nothing in the firmware ever asked whether the charging it
// was performing was achieving anything.
//
// Five minutes is far beyond any legitimate delay - the current supervision
// itself settles in CHARGE_CURRENT_GRACE_MS - and far below the days it takes
// to empty a pack. On a dock that has genuinely failed, the pack sleeps
// instead of draining, and retries when it is next docked.
#define CHARGE_NO_CURRENT_TIMEOUT_MS        (5 * 60 * 1000ul)

// Longest a pack will sit in the fault state with a charger attached before
// shutting down.
//
// The fault handler deliberately keeps re-checking while docked, because
// charging IS the cure for a flat pack and giving up would strand one that
// could recover. But if the charge path is broken the cure never arrives, and
// the re-checking itself is what finishes the cells off - the same way the
// pack this firmware was first run on reached zero.
//
// Half an hour is 360 attempts at FAULT_RETRY_MS. A charge that has not
// started by then is not going to, and re-docking retries it anyway.
#define FAULT_CHARGER_GIVEUP_MS             (30 * 60 * 1000ul)

// The self-recovering faults - temperature, AFE overcurrent / short circuit -
// get much longer, on and off the charger, instead of FAULT_CHARGER_GIVEUP_MS
// and FAULT_DISPLAY_TIME. They clear on their own: a pack docked hot straight
// after a boost run can take well over half an hour to come back under
// MAX_PACK_CHARGE_START_TEMP, and shutting it down first meant a cleaner found
// uncharged in the morning. The LEDs still go quiet after FAULT_DISPLAY_TIME;
// only the re-checking carries on, which costs a few mA.
#define FAULT_RECOVER_GIVEUP_MS             (2 * 60 * 60 * 1000ul)

// How often to log the cell voltages while charging or running the motor.
// Both states also log them on entry and on exit, so this only has to cover
// what happens in between - drift under a long charge, sag under a long run.
#define CELL_LOG_PERIOD_MS                  30000

// How long a fully charged pack stays awake on a dock with no cleaner talking
// to it before dropping into standby of its own accord.
//
// A pack inside a cleaner is told when to sleep: the cleaner asks, within a
// second or two of docking. A pack sitting in a charger on its own is never
// asked, and without this it would stay awake indefinitely - running the MCU
// and the AFE from the cells with the charge FET off, and topping itself back
// up every FULL_CHARGE_RECHECK_MS to pay for it. That is a charger a pack can
// live in for months.
//
// Standby rather than SHIP, deliberately: the RTC still wakes it to re-check
// and top up, and pulling it off the dock or the trigger wakes it at once.
// Balancing holds it off regardless - see where this is used.
#define DOCK_STANDBY_IDLE_MS                (5 * 60 * 1000ul)

// Once a cell reaches max charge volts, stop charging, let the pack settle,
// then retry - this many times before declaring the pack full. The pause is
// also when the balancer gets to work on the charge path, and it only starts
// after CELL_BALANCE_RELAX_MS of the pause has elapsed, so a pause shorter
// than the relax time does no balancing at all.
#define FULL_CHARGE_PAUSE_COUNT             4
#define FULL_CHARGE_PAUSE_MS                60000ul

// While sitting on the dock with the pack "full", re-check on this interval
// whether it has dropped back below CELL_FULL_CHARGE_RELEASE_VOLTAGE and needs
// a top-up. Covers balancing bleeding the top cell down, and plain
// self-discharge over days.
#define FULL_CHARGE_RECHECK_MS              (5 * 60 * 1000ul)

// How much the charge level may drift before sleep bothers to rewrite the
// emulated EEPROM. Anything below this is discarded rather than deferred -
// SHIP mode loses RAM, so the stored value is what the next boot starts from.
// At a ~20A draw 10mAh is about 1.8s of running, so a trigger pull shorter
// than that, followed by a sleep, will not be recorded. Set to 0 to store
// every change exactly.
#define EEPROM_CHARGE_TOLERANCE_UAH         (10 * 1000ul)   // 10mAh


// Both are tested with #if: set either to 0 to disable its output, or both to 0
// to disable the debug UART. Keep the macros defined (commenting them out
// triggers -Wundef).
#define SERIAL_DEBUG                        1 //Serial debug via the spare USART on the programming pins header
#define PROT_DEBUG_PRINT                    1

// Use the small built-in integer formatter (tiny_printf.c) for the debug log
// instead of the C library snprintf. newlib's snprintf costs ~2.6KB of flash
// and ~312B of RAM, and pulls in the whole heap (_malloc_r/_free_r/_realloc_r/
// _sbrk_r) purely as a side effect. Only the conversions the firmware actually
// uses are supported: %d %i %u %x %X %c %s %%, with an optional '0' flag,
// width and 'l' modifier. Set to 0 to go back to the C library.
#define TINY_PRINTF_ENABLE                  1

// What the cleaner is told the cells read, over the Dyson protocol
// (per-cell registers 0x2301..0x2307 and cell min/max 0x250B/0x250C).
//
// 1 = every one of them reports the pack AVERAGE, floored at the weakest
//     real cell of the snapshot. A failing cell sags hardest under the turbo
//     load, and the cleaner gates its boost mode on the cell readings it
//     sees - reporting per-cell values let one sagging cell block turbo on
//     a pack whose BMS protections were nowhere near tripping. The average
//     still falls as the pack empties, so the gauge behaviour is unchanged,
//     and the real per-cell readings never leave this firmware: the
//     discharge/charge safety checks, balancing and the AFE's own UV trip
//     all run on the true values.
// 0 = report each cell as measured, and min/max of those.
//
// The debug log always shows the true per-cell readings either way.
#define PROT_CELL_V_REPORT_AVG              1

// Trigger behaviour: 0 = momentary (hold to run), 1 = toggle (press to run/stop).
// Trigger behaviour:
//   0  stock - the motor runs while the trigger is physically held
//   1  latch - a press toggles; holding past TRIGGER_HOLD_MS clears the latch
//   2  hybrid - a short press toggles, a long press behaves exactly like 0
//
// Mode 2 is the default because it is a superset rather than a replacement: a
// quick tap leaves the motor running, while pressing and holding runs it only
// for as long as it is held, which is the behaviour the tool shipped with and
// the one the hand already knows. Neither gesture has to be learned at the
// expense of the other, and a long press always ends with the latch clear, so
// it doubles as the way out of one set by accident.
#define TRIGGER_TOGGLE_MODE                 1
// How long a press has to last to count as "held" rather than "tapped".
#define TRIGGER_HOLD_MS                     400
// Longest the motor runs on a latch (modes 1 and 2) before it is dropped, so a
// cleaner put down with the motor latched on does not run the pack flat. A
// trigger physically held at that moment keeps the motor running. The latch
// is also dropped by any fault and by a charger appearing.
#define TRIGGER_LATCH_MAX_MS                (60 * 60 * 1000ul)

//-----------------------------------------------------------------------------
// Passive cell balancing (BQ7693 internal balance FETs)
//-----------------------------------------------------------------------------
// The BQ7693003 (bq76930) internal balance drivers are limited to I_CB = 5mA per
// cell, and the bleed path runs through both external cell-input resistors
// (Rc, spec'd 500ohm min / 1k typ for this part), so the real current is
//     I = Vcell / (2*Rc + Rds_on)  ->  ~2mA @ Rc=1k, ~4mA @ Rc=500R
// times the ~70% balancing duty cycle. Budget ~2-3mA average.
// Near top of charge a cell moves ~1mV per 2.5mAh, so shifting a 10mV spread is
// an ~8 hour job. Balancing is therefore a maintenance task that runs across
// many dock sessions - it is NOT expected to converge within one charge.
#define CELL_BALANCE_ENABLE                 1

// Start bleeding a cell once it is this far above the lowest cell...
#define CELL_BALANCE_START_MV               25      //mV
// ...and stop that cell once it is back within this of the lowest (hysteresis).
#define CELL_BALANCE_STOP_MV                15      //mV
// Whole pack is considered balanced once max-min is at or below this. Must
// stay below START, or spreads between the two are never acted on.
#define CELL_BALANCE_TARGET_SPREAD_MV       20      //mV

/*
 * All three MUST stay above the AFE's inter-group measurement offset.
 *
 * The BQ76930 measures in two groups with separate references - VC1..VC5 and
 * VC6..VC10 - and they do not agree exactly. On the pack these numbers were
 * tuned against, group one reads about 10mV high and group two about 3mV low,
 * measured against a meter: a 13mV step that is constant from 3.6V to 4.15V,
 * which is what tells it apart from a real imbalance. A real one grows towards
 * the top of the charge; an offset does not.
 *
 * What that costs if a threshold sits below it:
 *
 *   START below  - balancing triggers on the offset alone and bleeds healthy
 *                  cells, making a well-matched pack worse.
 *   TARGET below - the pack can never be declared balanced, because the
 *                  measured spread has a floor it cannot go under.
 *   STOP below   - a cell in the high group can never satisfy its own stop
 *                  condition, and only the pack-wide TARGET ends its bleed.
 *
 * STOP and TARGET were 10 and 15 and sat under that floor, then 20 and 25 with
 * START at 30. They are now 15/20/25: the decisions are taken on settled
 * readings (CELL_BALANCE_SETTLE_MS), which removed a ~10mV error of the
 * balancer's own making, and on the second pack the channels agreed with a
 * meter to within ~11mV. That leaves STOP 2mV and TARGET 7mV above the 13mV
 * step of the first pack - tight, and the first thing to revisit if that pack
 * never reports BAL_DONE.
 *
 * Do not lower these to "make balancing testable" on a healthy pack. It will
 * balance, and it will be wrong.
 */

// Only balance near the top of charge, where cell voltage actually tracks SOC.
// Gated on the HIGHEST cell so a weak cell cannot block balancing forever.
#define CELL_BALANCE_MIN_CELL_MV            3900    //mV

// A spread larger than this is a failing cell, not an imbalance. Bleeding the
// healthy cells down to meet it would dump most of the pack as heat, so refuse.
#define CELL_BALANCE_MAX_SPREAD_MV          300     //mV

// Hard ceiling. If any cell reaches this, no more charge goes in, and that
// cell alone is bled until it is back below. Must stay comfortably below
// CELL_OVERVOLTAGE_TRIP (4250mV), which is the AFE's own trip.
#define CELL_BALANCE_OV_GUARD_MV            4200    //mV

// Balancing burns the imbalance off as heat inside the pack and runs unattended
// for hours on the dock, so it honours the charge temperature ceiling as well -
// the lower, start-of-charge one, since it is not a charge in progress.
#define CELL_BALANCE_MAX_TEMP               MAX_PACK_CHARGE_START_TEMP   //'C

// How many AFE-reported internal faults (DEVICE_XREADY) or external ALERT
// overrides (OVRD_ALERT) to absorb before faulting the pack.
//
// The datasheet says DEVICE_XREADY "may be set due to excessive system
// transients" and recommends the host simply clear it, and it warns that the
// ALERT pin has no internal debounce and needs protecting from noise. On a
// pack where PA28 picks up switching noise from the motor, treating the first
// event as a hard fault would strand the pack for a glitch. Each event is
// still logged, and the AFE has already dropped both FETs by itself, so
// absorbing one costs nothing in safety terms - a real internal fault
// re-latches immediately and trips this on the next check.
#define BQ_AFE_FAULT_TOLERANCE              3

// ...and forget them again after this long without one. Without a decay the
// allowance is spent once per power cycle: after the third transient every
// later one faults immediately, so an AFE that glitches once an hour would
// still strand the pack after three hours. It also stops a fault/recovery
// cycle inheriting an already-exhausted counter.
#define BQ_AFE_FAULT_DECAY_MS               (10 * 60 * 1000ul)

// How often the balancing decision is re-evaluated.
#define CELL_BALANCE_PERIOD_MS              10000
// Bleeding is switched off this long before each decision. A cell reads about
// 10mV high while its channel is bleeding, so deciding on live readings kept
// cells bleeding past their stop point. Costs ~10% of the bleed time at the
// period above.
#define CELL_BALANCE_SETTLE_MS              1000

// CELLBAL writes that may fail to read back in a row before the pack faults
// with BMS_ERR_I2C_FAIL. Each miss is retried on the next balancing tick, or
// on the next 250ms pass before standby.
#define CELL_BALANCE_HW_FAIL_LIMIT          3

// Let cells relax this long after the charge FET opens before trusting the
// measured spread - under charge, IR drop and surface charge dominate it.
#define CELL_BALANCE_RELAX_MS               20000

// LED indication while balancing. The two LEDs alternate left<->right, which is
// the one gesture no other state uses - every other pattern in this firmware
// (boot fade, charging breathe, fault blink-codes, standby blinks) drives both
// LEDs in unison. Time each side is lit, and brightness in percent.
#define CELL_BALANCE_LED_ALT_MS             500
#define CELL_BALANCE_LED_DUTY               40

#endif /* CONFIG_H_ */
