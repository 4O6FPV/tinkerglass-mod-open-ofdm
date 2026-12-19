/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * channels.c — OpenOFDM channel picker for the tinkerglass console: a dark status bar, a dark panel with cyan
 * accent rules, a sidebar (Scan Now, Raceband, Lowband) and the band's channel grid (R1-R4 | R5-R8 | E1 F1 F2 F4, or
 * L1-L4 | L5-L8) with each channel's status mark and signal bars. Drawn entirely with our own code and primitives.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "tg_contract.h"
#include "tg_open_ofdm_contract.h"
#include "tg_ui.h"
#include "tgc.h"
#include "view/ofdm_channels.h"

#define NUM_CH OFDM_NUM_CH

/* UI colour palette */
#define C_BAR    0xff131313u
#define C_PANEL  0xff202020u
#define C_RULE   0xff7de3ffu
#define C_WHITE  0xffffffffu
#define C_GREY   0xff9a9a9au
#define C_DIM    0xff4a4a4au
#define C_SEL    0xff3c3c3cu
#define C_GREEN  0xff00ff00u
#define C_DGREEN 0xff008000u
#define C_AMBER  0xffffb000u

typedef struct {
    int dbm;
    int hit;        /* 0 = none, 1 = OFDM narrow (17M), 2 = OFDM wide (27M) */
    int scanned;
} ch_row_t;

/* the two band pages, column by column as the goggles show them; a label not in OFDM_CH is below the radio's range */
static const char *const PAGE[2][3][4] = {
    { { "R1", "R2", "R3", "R4" }, { "R5", "R6", "R7", "R8" }, { "E1", "F1", "F2", "F4" } },
    { { "L1", "L2", "L3", "L4" }, { "L5", "L6", "L7", "L8" }, { NULL, NULL, NULL, NULL } },
};
static const int PAGE_COLS[2] = { 3, 2 };
static const char *const SIDE[3] = { "Scan Now", "Raceband", "Lowband" };

static int ch_of_label(const char *l) {
    if (!l) return -1;
    for (int i = 0; i < NUM_CH; i++) if (strcmp(OFDM_CH[i].label, l) == 0) return i;
    return -1;
}

static int read_saved_freq(const char *conf_path) {
    char buf[512];
    if (tgc_read(conf_path, buf, sizeof buf) < 0) return TG_OPEN_OFDM_DEFAULT_FREQ;
    const char *p = strstr(buf, "freq_mhz=");
    return p ? atoi(p + 9) : TG_OPEN_OFDM_DEFAULT_FREQ;
}

static void save_freq(const char *conf_path, const char *label, int freq_mhz) {
    char out[128];
    snprintf(out, sizeof out, "channel=%s\nfreq_mhz=%d\n", label, freq_mhz);
    tgc_write_atomic(conf_path, out, strlen(out), 0644);
}

static void read_mod_cfg(const char *cfg_path, char *band, size_t blen, int *gain, int *osd) {
    snprintf(band, blen, "auto");
    *gain = 12;
    *osd = 1;
    char buf[1024];
    if (!cfg_path || tgc_read(cfg_path, buf, sizeof buf) < 0) return;
    if (strstr(buf, "band=Wide")) snprintf(band, blen, "wide");
    else if (strstr(buf, "band=Narrow")) snprintf(band, blen, "narrow");
    else if (strstr(buf, "band=Auto")) snprintf(band, blen, "auto");
    const char *gp = strstr(buf, "gain=");
    if (gp) *gain = atoi(gp + 5);
    const char *op = strstr(buf, "osd=");
    if (op) *osd = atoi(op + 4);
}

/* rows[] in OFDM_CH order; returns how many channels the file had */
static int load_rows(ch_row_t rows[NUM_CH], const char *scan_path) {
    for (int i = 0; i < NUM_CH; i++) rows[i] = (ch_row_t){ .dbm = -120 };
    char buf[4096];
    if (!scan_path || tgc_read(scan_path, buf, sizeof buf) <= 0) return 0;
    int got = 0;
    for (char *p = buf; *p;) {
        char *eol = strchr(p, '\n');
        if (eol) *eol = 0;
        char lbl[16]; int fq = 0, dbm = -120, hit = 0; double c17 = 0, c27 = 0;
        if (sscanf(p, "%15s %d %d %lf %lf %d", lbl, &fq, &dbm, &c17, &c27, &hit) >= 3) {
            int i = ofdm_ch_index(fq);
            if (i >= 0) { rows[i] = (ch_row_t){ .dbm = dbm, .hit = hit, .scanned = 1 }; got++; }
        }
        if (!eol) break;
        p = eol + 1;
    }
    /* A VTX close by overloads the receiver and shows on channels 40-80 MHz away too (on the goggles, 2026-12-12: R1
     * at -40 dBm, R2/E1/L8 at -45..-53 with as much cyclic prefix): only hits near the strongest count */
    int best = -200;
    for (int i = 0; i < NUM_CH; i++) if (rows[i].hit && rows[i].dbm > best) best = rows[i].dbm;
    for (int i = 0; i < NUM_CH; i++) if (rows[i].hit && rows[i].dbm < best - 12) rows[i].hit = 0;
    return got;
}

static int level_of(const ch_row_t *r) {
    if (!r->scanned) return 0;
    return r->dbm > -45 ? 5 : r->dbm > -55 ? 4 : r->dbm > -65 ? 3 : r->dbm > -75 ? 2 : r->dbm > -85 ? 1 : 0;
}

/* ---- the screen ---- */
typedef struct {
    int page;               /* 0 Raceband, 1 Lowband */
    int focus;              /* 0 sidebar, 1 grid */
    int side;               /* sidebar row */
    int col, row;           /* grid cell */
    int saved_freq, gain;
    const char *band;       /* "narrow" / "wide" */
    int scanning, done, total;
    char status[80];
} view_t;

#define BAR_H   84
#define PAN_X   120
#define PAN_W   (TG_UI_W - 2 * PAN_X)
#define SIDE_W  440
#define PAGE_X  (PAN_X + SIDE_W + 40)
#define PAGE_W  (PAN_X + PAN_W - PAGE_X - 40)
#define CELL_W  360
#define CELL_H  140
#define GRID_Y  360

static void draw_bars(tg_ui *ui, int x, int y, int level) {
    for (int i = 0; i < 5; i++) {
        int h = 12 + i * 9;
        tg_ui_rect(ui, x + i * 14, y + 48 - h, 9, h, 0, i < level ? C_GREEN : C_DIM);
    }
}

static void draw_cell(tg_ui *ui, const view_t *v, const ch_row_t rows[NUM_CH], int c, int r) {
    const char *lbl = PAGE[v->page][c][r];
    if (!lbl) return;
    const int x = PAGE_X + c * (CELL_W + 20), y = GRID_Y + r * (CELL_H + 10);
    const int i = ch_of_label(lbl);
    const int sel = v->focus == 1 && v->col == c && v->row == r;
    if (sel) {
        tg_ui_rect(ui, x, y, CELL_W, CELL_H, 0, C_SEL);
        tg_ui_outline(ui, x, y, CELL_W, CELL_H, 0, 3, C_WHITE);
    }
    const ch_row_t *row = i >= 0 ? &rows[i] : NULL;
    /* status mark: green OpenOFDM narrow, amber OpenOFDM wide, grey nothing (yet) */
    uint32_t mark = !row ? C_DIM : row->hit == 1 ? C_GREEN : row->hit == 2 ? C_AMBER : row->scanned ? C_GREY : C_DIM;
    tg_ui_rect(ui, x + 22, y + 30, 30, 30, 0, mark);
    const int lw = tg_ui_text(ui, TG_FONT_TITLE, x + 72, y + 18, lbl, row ? C_WHITE : C_DIM);
    char s[48];
    if (!row) snprintf(s, sizeof s, "below range");
    else if (row->scanned) snprintf(s, sizeof s, "%d MHz  %d dBm", OFDM_CH[i].freq_mhz, row->dbm);
    else snprintf(s, sizeof s, "%d MHz", OFDM_CH[i].freq_mhz);
    tg_ui_text(ui, TG_FONT_SMALL, x + 72, y + 84, s, row ? C_GREY : C_DIM);
    if (row) draw_bars(ui, x + CELL_W - 92, y + 24, level_of(row));
    if (row && OFDM_CH[i].freq_mhz == v->saved_freq)
        tg_ui_text(ui, TG_FONT_SMALL, x + 72 + lw + 14, y + 36, "last", C_GREY);
}

static void draw(tg_ui *ui, const view_t *v, const ch_row_t rows[NUM_CH]) {
    char s[96];
    tg_ui_rect(ui, 0, 0, TG_UI_W, TG_UI_H, 0, 0xff000000u);

    /* status bar */
    tg_ui_rect(ui, 0, 0, TG_UI_W, BAR_H, 0, C_BAR);
    tg_ui_text(ui, TG_FONT_TITLE, 40, (BAR_H - tg_ui_line_height(ui, TG_FONT_TITLE)) / 2, "OPENOFDM", C_WHITE);
    const int ty = (BAR_H - tg_ui_line_height(ui, TG_FONT_BODY)) / 2;
    snprintf(s, sizeof s, "RF: OpenOFDM %s", ofdm_ch_label(v->saved_freq));
    tg_ui_text(ui, TG_FONT_BODY, 420, ty, s, C_WHITE);
    snprintf(s, sizeof s, "Mode: %s",
             strcmp(v->band, "wide") == 0 ? "Wide 27M" :
             strcmp(v->band, "narrow") == 0 ? "540p60 Narrow" : "Auto");
    tg_ui_text(ui, TG_FONT_BODY, 860, ty, s, C_WHITE);
    snprintf(s, sizeof s, "Gain: %d dB", v->gain);
    tg_ui_text(ui, TG_FONT_BODY, 1340, ty, s, C_WHITE);

    /* the menu: dark panel with cyan accent rules left and right */
    tg_ui_rect(ui, PAN_X, BAR_H, PAN_W, TG_UI_H - BAR_H, 0, C_PANEL);
    tg_ui_rect(ui, PAN_X, BAR_H, 2, TG_UI_H - BAR_H, 0, C_RULE);
    tg_ui_rect(ui, PAN_X + PAN_W - 2, BAR_H, 2, TG_UI_H - BAR_H, 0, C_RULE);
    tg_ui_rect(ui, PAN_X + SIDE_W, BAR_H + 30, 2, TG_UI_H - BAR_H - 60, 0, C_DIM);

    /* sidebar: the page in view is marked, the focused row filled */
    for (int k = 0; k < 3; k++) {
        const int y = BAR_H + 40 + k * 96;
        const int shown = (k == 0 && v->scanning) || (k > 0 && v->page == k - 1);
        if (v->focus == 0 && v->side == k) tg_ui_rect(ui, PAN_X + 2, y, SIDE_W - 2, 84, 0, C_SEL);
        if (shown) tg_ui_rect(ui, PAN_X + 2, y, 8, 84, 0, C_WHITE);
        tg_ui_text(ui, TG_FONT_STRONG, PAN_X + 50, y + (84 - tg_ui_line_height(ui, TG_FONT_STRONG)) / 2, SIDE[k],
                   v->focus == 0 && v->side == k ? C_WHITE : C_GREY);
        if (k > 0) tg_ui_text(ui, TG_FONT_STRONG, PAN_X + SIDE_W - 50, y + (84 - tg_ui_line_height(ui, TG_FONT_STRONG)) / 2,
                              ">", C_GREY);
    }

    /* the page: progress bar and its line, then the grid */
    const int pb_y = BAR_H + 70, pb_w = PAGE_W;
    tg_ui_rect(ui, PAGE_X, pb_y, pb_w, 28, 0, C_WHITE);
    const int fill = v->total ? pb_w * v->done / v->total : 0;
    if (fill > 0) tg_ui_rect(ui, PAGE_X, pb_y, fill, 28, 0, v->scanning ? C_DGREEN : C_GREEN);
    tg_ui_text(ui, TG_FONT_BODY, PAGE_X, pb_y + 48, v->status, C_WHITE);
    tg_ui_text(ui, TG_FONT_STRONG, PAGE_X, GRID_Y - 60, v->page ? "Lowband" : "Raceband", C_GREY);

    for (int c = 0; c < PAGE_COLS[v->page]; c++)
        for (int r = 0; r < 4; r++) draw_cell(ui, v, rows, c, r);

    tg_ui_text(ui, TG_FONT_SMALL, PAGE_X, TG_UI_H - 70,
               v->scanning ? "Scanning...   BACK  stop" : v->focus ? "OK  watch     BACK  menu" : "OK  select     BACK  close",
               C_GREY);
    tg_ui_present(ui);
}

/* a usable cell from (col,row) on, stepping dc/dr; 0 if none */
static int grid_step(view_t *v, int dc, int dr) {
    int c = v->col, r = v->row;
    for (;;) {
        c += dc; r += dr;
        if (c < 0 || c >= PAGE_COLS[v->page] || r < 0 || r > 3) return 0;
        if (ch_of_label(PAGE[v->page][c][r]) >= 0) { v->col = c; v->row = r; return 1; }
    }
}

static void grid_enter(view_t *v) {
    v->focus = 1;
    v->col = v->row = 0;
    if (ch_of_label(PAGE[v->page][0][0]) < 0) grid_step(v, 0, 1);
    /* on the last channel when it is on this page */
    for (int c = 0; c < PAGE_COLS[v->page]; c++)
        for (int r = 0; r < 4; r++) {
            int i = ch_of_label(PAGE[v->page][c][r]);
            if (i >= 0 && OFDM_CH[i].freq_mhz == v->saved_freq) { v->col = c; v->row = r; }
        }
}

static void grid_to_channel(view_t *v, int ch) {
    for (int p = 0; p < 2; p++)
        for (int c = 0; c < PAGE_COLS[p]; c++)
            for (int r = 0; r < 4; r++)
                if (ch_of_label(PAGE[p][c][r]) == ch) { v->page = p; v->focus = 1; v->col = c; v->row = r; return; }
}

/* The scan in a child; its results file grows a line a channel (open_ofdm_view scan writes <out>.tmp as it goes) */
static void do_scan(tg_ui *ui, view_t *v, ch_row_t rows[NUM_CH], const char *scan_path) {
    char tmp[300], gain_s[16];
    snprintf(tmp, sizeof tmp, "%s.tmp", scan_path);
    snprintf(gain_s, sizeof gain_s, "%d", v->gain);
    unlink(tmp);
    pid_t pid = fork();
    if (pid == 0) {
        const char *bin = TG_PATH_CURRENT "/mods/open_ofdm/bin/open_ofdm_view";
        execl(bin, "open_ofdm_view", "scan", "--gain", gain_s, "--out", scan_path, (char *)NULL);
        _exit(127);
    }
    if (pid < 0) { snprintf(v->status, sizeof v->status, "Scan failed to start"); return; }
    v->scanning = 1; v->done = 0; v->total = NUM_CH;
    for (int i = 0; i < NUM_CH; i++) rows[i] = (ch_row_t){ .dbm = -120 };
    int st = 0;
    for (;;) {
        pid_t w = waitpid(pid, &st, WNOHANG);
        v->done = load_rows(rows, tmp);
        snprintf(v->status, sizeof v->status, "Scanning %d / %d", v->done, NUM_CH);
        draw(ui, v, rows);
        if (w == pid || w < 0) break;
        int k = tg_ui_key(ui, 150);
        if (k == TG_UI_BACK || k == TG_UI_EXIT) { kill(pid, SIGTERM); waitpid(pid, &st, 0); break; }
    }
    v->scanning = 0;
    const int got = load_rows(rows, scan_path);
    v->done = got;
    int found = 0, best = -1;
    for (int i = 0; i < NUM_CH; i++)
        if (rows[i].hit) { found++; if (best < 0 || rows[i].dbm > rows[best].dbm) best = i; }
    if (!got) snprintf(v->status, sizeof v->status, "Scan stopped");
    else if (!found) snprintf(v->status, sizeof v->status, "Scanning done: no OpenOFDM signal found");
    else snprintf(v->status, sizeof v->status, "Scanning done: %d OpenOFDM found", found);
    if (best >= 0) grid_to_channel(v, best);
}

int main(int argc, char **argv) {
    const int straight = argc > 1 && !strcmp(argv[1], "--last");     /* the last channel, without the list */
    const char *data_dir = getenv("TG_DATA_DIR");
    const char *cfg_file = getenv("TG_CONFIG_FILE");
    char conf_path[256] = "", scan_path[256] = "";
    if (data_dir && data_dir[0]) {
        snprintf(conf_path, sizeof conf_path, "%s/%s", data_dir, TG_OPEN_OFDM_CONF_FILE);
        snprintf(scan_path, sizeof scan_path, "%s/scan-results.txt", data_dir);
    } else {
        snprintf(scan_path, sizeof scan_path, "/tmp/open_ofdm-scan.txt");
    }

    char band[16]; int gain = 12, osd = 1;
    read_mod_cfg(cfg_file, band, sizeof band, &gain, &osd);
    view_t v = { .saved_freq = conf_path[0] ? read_saved_freq(conf_path) : TG_OPEN_OFDM_DEFAULT_FREQ,
                 .gain = gain, .band = band, .total = NUM_CH };
    ch_row_t rows[NUM_CH];
    v.done = load_rows(rows, scan_path);
    snprintf(v.status, sizeof v.status, v.done ? "Last scan" : "Scan Ready");

    /* start on the last channel's page, in the grid */
    const int last = ofdm_ch_index(v.saved_freq);
    if (last >= 0) grid_to_channel(&v, last);
    else grid_enter(&v);
    v.side = v.page + 1;

    int launch = straight ? last : -1;
    tg_ui *ui = launch >= 0 ? NULL : tg_ui_open("open_ofdm_channels");
    if (launch < 0) {
        if (!ui) return 1;
        tg_ui_key_sounds(ui);
    }
    while (launch < 0) {
        draw(ui, &v, rows);
        const int k = tg_ui_key(ui, 500);
        if (k == TG_UI_EXIT) break;
        if (v.focus == 0) {
            if (k == TG_UI_UP && v.side > 0) v.side--;
            else if (k == TG_UI_DOWN && v.side < 2) v.side++;
            else if (k == TG_UI_BACK) break;
            else if (k == TG_UI_OK || k == TG_UI_RIGHT) {
                if (v.side == 0) { if (k == TG_UI_OK) do_scan(ui, &v, rows, scan_path); }
                else { v.page = v.side - 1; grid_enter(&v); }
            }
            if (v.side > 0) v.page = v.side - 1;      /* the band under the cursor is shown */
        } else {
            if (k == TG_UI_UP) grid_step(&v, 0, -1);
            else if (k == TG_UI_DOWN) grid_step(&v, 0, 1);
            else if (k == TG_UI_RIGHT) grid_step(&v, 1, 0);
            else if (k == TG_UI_LEFT) { if (!grid_step(&v, -1, 0)) { v.focus = 0; v.side = v.page + 1; } }
            else if (k == TG_UI_BACK) { v.focus = 0; v.side = v.page + 1; }
            else if (k == TG_UI_OK) { launch = ch_of_label(PAGE[v.page][v.col][v.row]); if (launch >= 0) break; }
        }
    }
    if (ui) tg_ui_close(ui);

    if (launch < 0) return 0;
    if (rows[launch].hit == 1) snprintf(band, sizeof band, "narrow");
    else if (rows[launch].hit == 2) snprintf(band, sizeof band, "wide");
    if (conf_path[0]) save_freq(conf_path, OFDM_CH[launch].label, OFDM_CH[launch].freq_mhz);

    char freq_s[16], gain_s[16], osd_s[8];
    snprintf(freq_s, sizeof freq_s, "%d", OFDM_CH[launch].freq_mhz);
    snprintf(gain_s, sizeof gain_s, "%d", gain);
    snprintf(osd_s, sizeof osd_s, "%d", osd);

    const char *bin = TG_PATH_CURRENT "/mods/open_ofdm/bin/open_ofdm_view";
    execl(bin, "open_ofdm_view", "-f", freq_s, "--band", band, "--gain", gain_s, "--osd", osd_s, (char *)NULL);
    return 1;
}
