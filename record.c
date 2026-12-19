/*
 * record — the goggles' recorder while OpenOFDM runs (Goggles 3, fw 01.00.1600).
 *
 * DJI's media service encodes what the display shows and writes the usual DJI_nnnn.MOV; only the ways to it ask for an
 * aircraft: the shortcut bar's Record (stock_ui.c) and the handler of the buttons. While OpenOFDM runs, both lead here,
 * and so does the pilot's switch: Betaflight's OSD element "AUX value" brings it over the video link (view/rec_switch.h).
 * The way to the recorder is the Analog mod's (record.c, MacieGx and others). The panel runs at DJI's own rate here, so
 * its recorder's frame rate stays as it is.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>

#include "record.h"
#include "stock_ui.h"

enum { BY_MOTOR_UP = 4, BY_MOTOR_OFF = 5, BY_SWITCH = 100 };
enum { IDLE = 1, STARTING, RECORDING, STOPPING };       /* media_rec_record_status_e */
#define SETTLE_ROUNDS 8         /* 2 s: the status file is still the last run's when a viewer starts */
#define TRIES         20        /* rounds (5 s) a start or stop is tried again (it is still stopping, no card yet) */

static const tg_host *H;
static struct { void *(*get)(void); int (*start)(void *), (*stop)(void *), (*state)(void *); } R;
static volatile int g_ours;     /* started while OpenOFDM runs */

static int state(void) { return R.get ? R.state(R.get()) : IDLE; }
int ofdm_record_runs(void) { const int s = state(); return s == STARTING || s == RECORDING; }

static int go(int want, int by)
{
    const int s = state();
    if (s == STOPPING) return -1;
    const int r = want ? R.start(R.get()) : R.stop(R.get());
    if (r == 0) g_ours = want;
    TG_LOG(H, r ? TG_WARN : TG_INFO, "recording: %s (by %d, was %d): %d", want ? "start" : "stop", by, s, r);
    return r;
}

int ofdm_record_press(int trigger, int long_press)
{
    if (!R.get || !ofdm_stock_ui_active()) return 0;
    if (!long_press && trigger != BY_MOTOR_UP && trigger != BY_MOTOR_OFF) go(!ofdm_record_runs(), trigger);
    return 1;
}

/* GlassCoolie::handleRecordCaptureKeyEvent(bool, unsigned char) */
__attribute__((visibility("default")))
void _ZN11GlassCoolie27handleRecordCaptureKeyEventEbh(void *self, _Bool long_press, unsigned char trigger)
{
    static void (*real)(void *, _Bool, unsigned char);
    if (!real) real = (void (*)(void *, _Bool, unsigned char))dlsym(RTLD_NEXT, "_ZN11GlassCoolie27handleRecordCaptureKeyEventEbh");
    if (!ofdm_record_press(trigger, long_press) && real) real(self, long_press, trigger);
}

void ofdm_record_step(int on, int sw)
{
    static int last = -1, rounds, tries;
    if (!R.get) return;
    if (!on) {
        last = -1; rounds = 0; tries = 0;
        if (g_ours && ofdm_record_runs()) go(0, BY_SWITCH);
        g_ours = 0;
        return;
    }
    if (rounds < SETTLE_ROUNDS) { rounds++; return; }
    const int want = ofdm_record_wanted(sw, last, ofdm_record_runs());
    if (want >= 0 && go(want, BY_SWITCH) != 0 && ++tries < TRIES) return;      /* again next round */
    tries = 0;
    if (sw >= 0) last = sw;
}

void ofdm_record_start(const tg_host *host)
{
    H = host;
    void *get = dlsym(RTLD_DEFAULT, "_ZN13RecordManager11getInstanceEv");
    *(void **)&R.start = dlsym(RTLD_DEFAULT, "_ZN13RecordManager11startRecordEv");
    *(void **)&R.stop = dlsym(RTLD_DEFAULT, "_ZN13RecordManager10stopRecordEv");
    *(void **)&R.state = dlsym(RTLD_DEFAULT, "_ZN13RecordManager11getRecStateEv");
    if (get && R.start && R.stop && R.state) *(void **)&R.get = get;
    else TG_LOG(H, TG_WARN, "no recording while OpenOFDM runs: missing symbols");
}
