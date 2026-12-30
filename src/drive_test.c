// SPDX-License-Identifier: BSD-3-Clause
// Bench test support: telemetry for every control loop iteration, read-back
// of the real throttle pulses, and scripted direction changes.
//
// Lines in both directions are "<fields>*<xor checksum, 2 hex digits>\n".
//
// To the laptop:
//   I,drive_test,<version>,<pulse read-back ok>,<reason of the last reset>
//   D,<seq>,...            one per loop iteration, see send_record()
//   B,<seq>,...            the same, repeated on request
//   G,<seq>                older records than this are gone
//   S,<id>                 trial started
//   E,<id>,<reason>        trial ended ("done" or why it was aborted)
//   N,<id>,<reason>        trial refused
// From the laptop:
//   V                      identify
//   M,<0|1>                manual driving with the triggers (default 0)
//   H,<0|1>                hands-free trials, see below (default 0)
//   X                      abort the trial
//   A,0                    disarm; only L2+R2 on the controller arm again
//   R,<seq>,<count>        repeat these records (the last 80 s are kept)
//   T,<id>,<F|R>,<amp1>,<ms1>,<gap ms>,<amp2>,<ms2>,<gap2 ms>,<ramp ms>[,<tap ms>,<neutral ms>]
//       First direction (F = R2, R = L2) at amp1, neutral for gap, opposite
//       direction at amp2. If gap2 > 0: neutral for gap2, then the opposite
//       direction again. Amplitudes are trigger values, 0..255. Tap and
//       neutral are the times of the reverse assist, which is off without.
//
// Trials only run while the controller is connected and armed, and the
// triggers are released. In addition either L1 must be held, or hands-free
// trials be allowed: the laptop has to repeat H,1 at least once per second.
// Any button or trigger pressed after the first H,1, also between trials,
// stops them until the laptop sends H,0.

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "hardware/structs/vreg_and_chip_reset.h"
#include "hardware/uart.h"
#include "hardware/watchdog.h"
#include "pico/critical_section.h"
#include "pico/stdlib.h"

#include "drive_test.h"
#include "pulse_measure.pio.h"

#define PROTOCOL_VERSION 4

// Longest a trial may spend in one phase
#define MAX_PHASE_MS 3000
// Real triggers must stay below this during a trial
#define TRIGGER_IDLE_MAX 30
// Hands-free trials stop if the laptop was silent for this long
#define HANDS_FREE_TIMEOUT_US (1000 * 1000)
#define HAT_RELEASED 8

#define FLAG_ARMED  1
#define FLAG_FRESH  2
#define FLAG_TRIAL  4
#define FLAG_RAMP   8
#define FLAG_MANUAL 16
#define FLAG_HANDS_FREE 32
#define FLAG_STOPPED 64 // hands-free ended from the controller

struct range {
	uint8_t min, max;
};

struct report_stats {
	uint32_t count;
	uint32_t max_gap_us;
	uint32_t lost;     // skipped values of the controller's counter
	uint32_t repeated; // counter did not advance
	struct range l2, r2, rx;
};

static critical_section_t stats_lock;
static struct report_stats stats;
static uint64_t last_report_us;
static uint8_t last_counter;

static struct drive_test_config cfg;

static char tx[2048];
static unsigned int tx_head, tx_tail; // free-running
static char rx_line[80];
static unsigned int rx_len;

static PIO sense_pio;
static int sense_sm = -1;
static uint32_t sense_high; // clocks, 0 = none yet
static struct {
	uint32_t count, min, max; // high times, in clocks
	uint32_t bad_width, bad_period, dropped;
} pulses;
static uint32_t expected[2]; // current and previous pulse, in clocks

struct phase {
	uint8_t l2, r2;
	uint16_t iterations;
};

static struct {
	bool requested, running, abort;
	unsigned long id;
	uint16_t ramp_ms, tap_ms, neutral_ms;
	struct phase phases[5];
	unsigned int num_phases, phase;
	uint16_t left;
} trial;

// What one loop iteration saw and did
struct record {
	uint32_t ms;
	uint16_t buttons;
	int16_t throttle;
	uint16_t pulse_min, pulse_max; // 0.1 us
	uint16_t max_gap;              // 0.1 ms
	uint8_t flags;
	uint8_t l2, r2, rx;
	struct range l2_range, r2_range, rx_range;
	uint8_t reports, lost, repeated;
	uint8_t pulses, bad_width, bad_period, dropped;
};

// 32 bytes each: 128 KiB for 82 s
#define HISTORY_COUNT 4096
static struct record history[HISTORY_COUNT];
static uint32_t next_seq;
static struct {
	uint32_t next, end;
} repeat;

static bool manual;
static bool disarm;
static struct {
	bool active;  // since the first H,1
	bool stopped; // from the controller; stays until the laptop sends H,0
	uint64_t last_us;
} hands_free;
static struct bt_hid_state raw;
static uint8_t flags;

static uint8_t checksum(const char *s, size_t len)
{
	uint8_t sum = 0;
	while (len--) {
		sum ^= (uint8_t)*s++;
	}
	return sum;
}

// Queues a line; drops it (whole) if the UART can't keep up
static void __attribute__((format(printf, 1, 2))) send(const char *fmt, ...)
{
	char line[200];
	va_list args;

	va_start(args, fmt);
	int len = vsnprintf(line, sizeof(line) - 5, fmt, args);
	va_end(args);
	if (len < 0 || len >= (int)sizeof(line) - 5) {
		return;
	}
	len += snprintf(line + len, 5, "*%02X\n", checksum(line, len));

	if (sizeof(tx) - (tx_head - tx_tail) < (unsigned int)len) {
		return;
	}
	for (int i = 0; i < len; i++) {
		tx[tx_head++ % sizeof(tx)] = line[i];
	}
}

void drive_test_init(void)
{
	critical_section_init(&stats_lock);
}

void drive_test_on_report(uint8_t l2, uint8_t r2, uint8_t rx, uint8_t counter)
{
	uint64_t now = time_us_64();

	critical_section_enter_blocking(&stats_lock);
	if (last_report_us != 0) {
		uint32_t gap = now - last_report_us;
		uint8_t advance = (counter - last_counter) & 0x3f;

		if (gap > stats.max_gap_us) {
			stats.max_gap_us = gap;
		}
		if (advance == 0) {
			stats.repeated++;
		} else {
			stats.lost += advance - 1;
		}
	}
	last_report_us = now;
	last_counter = counter;

#define UPDATE(r, v) do { \
		if (stats.count == 0 || (v) < (r).min) (r).min = (v); \
		if (stats.count == 0 || (v) > (r).max) (r).max = (v); \
	} while (0)
	UPDATE(stats.l2, l2);
	UPDATE(stats.r2, r2);
	UPDATE(stats.rx, rx);
#undef UPDATE
	stats.count++;
	critical_section_exit(&stats_lock);
}

static bool sense_start(void)
{
	PIO pios[] = { pio0, pio1 };

	// The WiFi/Bluetooth chip's driver already claimed what it needs
	for (unsigned int i = 0; i < 2; i++) {
		if (!pio_can_add_program(pios[i], &pulse_measure_program)) {
			continue;
		}
		int sm = pio_claim_unused_sm(pios[i], false);
		if (sm < 0) {
			continue;
		}

		unsigned int offset = pio_add_program(pios[i], &pulse_measure_program);
		pio_sm_config c = pulse_measure_program_get_default_config(offset);
		sm_config_set_jmp_pin(&c, cfg.sense_pin);
		sm_config_set_in_shift(&c, false, false, 32);
		sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
		pio_sm_init(pios[i], sm, offset, &c);
		pio_sm_set_enabled(pios[i], sm, true);

		sense_pio = pios[i];
		sense_sm = sm;
		return true;
	}

	return false;
}

static const char *reset_cause = "unknown";

static const char *reset_reason(void)
{
	uint32_t reset = vreg_and_chip_reset_hw->chip_reset;

	if (watchdog_enable_caused_reboot()) {
		return "watchdog";
	} else if (watchdog_caused_reboot()) {
		return "software";
	} else if (reset & VREG_AND_CHIP_RESET_CHIP_RESET_HAD_PSM_RESTART_BITS) {
		return "debugger";
	} else if (reset & VREG_AND_CHIP_RESET_CHIP_RESET_HAD_RUN_BITS) {
		return "RUN-pin";
	} else if (reset & VREG_AND_CHIP_RESET_CHIP_RESET_HAD_POR_BITS) {
		return "power-on-or-supply-dip";
	}
	return "unknown";
}

static void identify(void)
{
	send("I,drive_test,%d,%d,%s", PROTOCOL_VERSION, sense_sm >= 0, reset_cause);
}

static void send_record(char type, uint32_t seq)
{
	const struct record *r = &history[seq % HISTORY_COUNT];

	send("%c,%lu,%lu,%u,%u,%u,%u,%x,%u,%u,%u,%u,%u,%u,%u,%lu,%u,%u,%d,%u,%u,%u,%u,%u,%u",
			type, (unsigned long)seq, (unsigned long)r->ms, r->flags,
			r->l2, r->r2, r->rx, r->buttons,
			r->l2_range.min, r->l2_range.max, r->r2_range.min, r->r2_range.max,
			r->rx_range.min, r->rx_range.max,
			r->reports, r->max_gap * 100ul, r->lost, r->repeated, r->throttle,
			r->pulses, r->pulse_min, r->pulse_max,
			r->bad_width, r->bad_period, r->dropped);
}

// Sends requested records while the UART has nothing newer to send
static void repeat_poll(void)
{
	if (repeat.next >= repeat.end || tx_head != tx_tail) {
		return;
	}

	uint32_t oldest = next_seq > HISTORY_COUNT ? next_seq - HISTORY_COUNT : 0;
	if (repeat.next < oldest) {
		send("G,%lu", (unsigned long)oldest);
		repeat.next = oldest;
		return;
	}
	send_record('B', repeat.next++);
}

void drive_test_start(const struct drive_test_config *config)
{
	cfg = *config;
	expected[0] = expected[1] = cfg.mid_ticks * cfg.cycles_per_tick;
	// Before the watchdog is enabled, which changes the answer
	reset_cause = reset_reason();
	sense_start();
	identify();
}

static bool differs(uint32_t a, uint32_t b)
{
	// One PWM tick of tolerance
	return a > b + cfg.cycles_per_tick || b > a + cfg.cycles_per_tick;
}

static void sense_poll(void)
{
	static unsigned int skip = 4; // the first ones are partial

	if (sense_sm < 0) {
		return;
	}

	const uint32_t stall = 1u << (PIO_FDEBUG_RXSTALL_LSB + sense_sm);
	if (sense_pio->fdebug & stall) {
		sense_pio->fdebug = stall; // write 1 to clear
		pulses.dropped++;
		sense_high = 0;
	}

	while (!pio_sm_is_rx_fifo_empty(sense_pio, sense_sm)) {
		uint32_t word = pio_sm_get(sense_pio, sense_sm);
		uint32_t clocks = (word >> 1) * 2;

		if (skip > 0) {
			skip--;
			continue;
		}
		if (word & 1) {
			if (sense_high != 0 &&
			    differs(sense_high + clocks, cfg.period_ticks * cfg.cycles_per_tick)) {
				pulses.bad_period++;
			}
			sense_high = 0;
			continue;
		}

		sense_high = clocks;
		if (pulses.count == 0 || clocks < pulses.min) {
			pulses.min = clocks;
		}
		if (pulses.count == 0 || clocks > pulses.max) {
			pulses.max = clocks;
		}
		pulses.count++;
		// A new width starts with the next period, so the previous one
		// is still fine
		if (differs(clocks, expected[0]) && differs(clocks, expected[1])) {
			pulses.bad_width++;
		}
	}
}

static void add_phase(uint8_t l2, uint8_t r2, unsigned int ms)
{
	unsigned int iterations = (ms + cfg.loop_period_ms - 1) / cfg.loop_period_ms;

	if (iterations > 0) {
		trial.phases[trial.num_phases++] = (struct phase){ l2, r2, iterations };
	}
}

static void parse_trial(const char *args)
{
	unsigned long id;
	unsigned int amp1, ms1, gap, amp2, ms2, gap2, ramp, tap = 0, neutral = 0;
	char dir;

	int count = sscanf(args, "%lu,%c,%u,%u,%u,%u,%u,%u,%u,%u,%u", &id, &dir, &amp1, &ms1,
			&gap, &amp2, &ms2, &gap2, &ramp, &tap, &neutral);
	if (count != 9 && count != 11) {
		return;
	}
	if (trial.running || trial.requested) {
		send("N,%lu,busy", id);
		return;
	}
	if ((dir != 'F' && dir != 'R') || amp1 > 255 || amp2 > 255 ||
	    ms1 > MAX_PHASE_MS || gap > MAX_PHASE_MS || ms2 > MAX_PHASE_MS ||
	    gap2 > MAX_PHASE_MS || ramp > MAX_PHASE_MS ||
	    tap > MAX_PHASE_MS || neutral > MAX_PHASE_MS) {
		send("N,%lu,range", id);
		return;
	}

	bool r2_first = dir == 'F';
	memset(&trial, 0, sizeof(trial));
	trial.id = id;
	trial.ramp_ms = ramp;
	trial.tap_ms = tap;
	trial.neutral_ms = neutral;
	add_phase(r2_first ? 0 : amp1, r2_first ? amp1 : 0, ms1);
	add_phase(0, 0, gap);
	add_phase(r2_first ? amp2 : 0, r2_first ? 0 : amp2, ms2);
	if (gap2 > 0) {
		add_phase(0, 0, gap2);
		add_phase(r2_first ? amp2 : 0, r2_first ? 0 : amp2, ms2);
	}
	trial.requested = trial.num_phases > 0;
}

static void handle_line(char *line, unsigned int len)
{
	char *star = strrchr(line, '*');

	// Abort works even if the line was damaged
	if (line[0] == 'X') {
		trial.abort = true;
		return;
	}
	if (star == NULL || line + len - star != 3 ||
	    strtoul(star + 1, NULL, 16) != checksum(line, star - line)) {
		return;
	}
	*star = '\0';

	if (strcmp(line, "V") == 0) {
		identify();
	} else if (strcmp(line, "A,0") == 0) {
		disarm = true;
	} else if (strcmp(line, "M,0") == 0) {
		manual = false;
	} else if (strcmp(line, "M,1") == 0) {
		manual = true;
	} else if (strcmp(line, "H,0") == 0) {
		hands_free.active = hands_free.stopped = false;
	} else if (strcmp(line, "H,1") == 0) {
		hands_free.active = !hands_free.stopped;
		hands_free.last_us = time_us_64();
	} else if (strncmp(line, "R,", 2) == 0) {
		unsigned long from, count;
		if (sscanf(line + 2, "%lu,%lu", &from, &count) == 2 &&
		    from < next_seq && count <= HISTORY_COUNT) {
			repeat.next = from;
			repeat.end = from + count < next_seq ? from + count : next_seq;
		}
	} else if (strncmp(line, "T,", 2) == 0) {
		parse_trial(line + 2);
	}
}

static void uart_poll(void)
{
	while (tx_head != tx_tail && uart_is_writable(uart_default)) {
		uart_putc_raw(uart_default, tx[tx_tail++ % sizeof(tx)]);
	}

	while (uart_is_readable(uart_default)) {
		char c = uart_getc(uart_default);
		if (c == '\n' || c == '\r') {
			rx_line[rx_len] = '\0';
			if (rx_len > 0) {
				handle_line(rx_line, rx_len);
			}
			rx_len = 0;
		} else if (rx_len < sizeof(rx_line) - 1) {
			rx_line[rx_len++] = c;
		}
	}
}

void drive_test_wait(void)
{
	static uint64_t next;
	uint64_t now = time_us_64();

	next += cfg.loop_period_ms * 1000;
	if (next < now) {
		// First call, or the loop was held up
		next = now + cfg.loop_period_ms * 1000;
	}
	while (time_us_64() < next) {
		uart_poll();
		sense_poll();
		repeat_poll();
	}
}

bool drive_test_disarm(void)
{
	bool requested = disarm;

	disarm = false;
	return requested;
}

static bool controller_touched(void)
{
	return raw.buttons != 0 || raw.hat != HAT_RELEASED ||
		raw.l2 > TRIGGER_IDLE_MAX || raw.r2 > TRIGGER_IDLE_MAX;
}

static bool laptop_silent(void)
{
	return time_us_64() - hands_free.last_us > HANDS_FREE_TIMEOUT_US;
}

static void hands_free_update(bool armed)
{
	if (!armed) {
		// Arming again needs the triggers, that is not a stop
		hands_free.active = false;
	} else if (hands_free.active && controller_touched()) {
		hands_free.active = false;
		hands_free.stopped = true;
	}
}

static const char *trial_blocked(bool armed, bool fresh)
{
	if (trial.abort) {
		return "stopped";
	} else if (!armed) {
		return "not-armed";
	} else if (!fresh) {
		return "stale-input";
	} else if (hands_free.stopped) {
		return "controller";
	} else if (hands_free.active) {
		return laptop_silent() ? "laptop-silent" : NULL;
	} else if (!(raw.buttons & BT_HID_BUTTON_L1)) {
		return "L1-released";
	} else if (raw.l2 > TRIGGER_IDLE_MAX || raw.r2 > TRIGGER_IDLE_MAX) {
		return "trigger-pressed";
	}
	return NULL;
}

bool drive_test_override(struct bt_hid_state *state, bool armed, bool fresh,
		uint16_t *ramp_ms, uint16_t *tap_ms, uint16_t *neutral_ms)
{
	raw = *state;
	hands_free_update(armed);
	flags = (armed ? FLAG_ARMED : 0) | (fresh ? FLAG_FRESH : 0) |
		(manual ? FLAG_MANUAL : 0) | (hands_free.active && !laptop_silent() ? FLAG_HANDS_FREE : 0) |
		(hands_free.stopped ? FLAG_STOPPED : 0);

	if (trial.requested || trial.running) {
		const char *blocked = trial_blocked(armed, fresh);

		if (blocked != NULL) {
			send("%c,%lu,%s", trial.running ? 'E' : 'N', trial.id, blocked);
			trial.requested = trial.running = false;
		} else if (trial.requested) {
			trial.requested = false;
			trial.running = true;
			trial.left = trial.phases[0].iterations;
			send("S,%lu", trial.id);
		} else if (--trial.left == 0) {
			if (++trial.phase == trial.num_phases) {
				trial.running = false;
				send("E,%lu,done", trial.id);
			} else {
				trial.left = trial.phases[trial.phase].iterations;
			}
		}
	}
	trial.abort = false;

	if (trial.running) {
		state->l2 = trial.phases[trial.phase].l2;
		state->r2 = trial.phases[trial.phase].r2;
		state->rx = 128;
		*ramp_ms = trial.ramp_ms;
		*tap_ms = trial.tap_ms;
		*neutral_ms = trial.neutral_ms;
		flags |= FLAG_TRIAL;
	} else if (!manual) {
		state->l2 = 0;
		state->r2 = 0;
		state->rx = 128;
	}

	return trial.running;
}

_Static_assert(sizeof(struct record) == 32, "history needs more RAM than planned");

static uint32_t at_most(uint32_t value, uint32_t max)
{
	return value < max ? value : max;
}

void drive_test_output(int16_t throttle, bool ramp_on)
{
	struct report_stats s;

	expected[1] = expected[0];
	expected[0] = (cfg.mid_ticks + throttle) * cfg.cycles_per_tick;

	critical_section_enter_blocking(&stats_lock);
	s = stats;
	memset(&stats, 0, sizeof(stats));
	critical_section_exit(&stats_lock);
	if (s.count == 0) {
		s.l2 = (struct range){ raw.l2, raw.l2 };
		s.r2 = (struct range){ raw.r2, raw.r2 };
		s.rx = (struct range){ raw.rx, raw.rx };
	}

	const uint32_t mhz = clock_get_hz(clk_sys) / 1000000;
	history[next_seq % HISTORY_COUNT] = (struct record){
		.ms = time_us_64() / 1000,
		.buttons = raw.buttons,
		.throttle = throttle,
		.pulse_min = at_most(pulses.min * 10 / mhz, UINT16_MAX),
		.pulse_max = at_most(pulses.max * 10 / mhz, UINT16_MAX),
		.max_gap = at_most(s.max_gap_us / 100, UINT16_MAX),
		.flags = flags | (ramp_on ? FLAG_RAMP : 0),
		.l2 = raw.l2,
		.r2 = raw.r2,
		.rx = raw.rx,
		.l2_range = s.l2,
		.r2_range = s.r2,
		.rx_range = s.rx,
		.reports = at_most(s.count, UINT8_MAX),
		.lost = at_most(s.lost, UINT8_MAX),
		.repeated = at_most(s.repeated, UINT8_MAX),
		.pulses = at_most(pulses.count, UINT8_MAX),
		.bad_width = at_most(pulses.bad_width, UINT8_MAX),
		.bad_period = at_most(pulses.bad_period, UINT8_MAX),
		.dropped = at_most(pulses.dropped, UINT8_MAX),
	};
	memset(&pulses, 0, sizeof(pulses));
	send_record('D', next_seq++);
}
