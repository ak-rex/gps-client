#define _GNU_SOURCE
#include <dirent.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include "lvgl.h"
#include "ui.h"

#define TOP_BIG 46
#define TOP_SMALL 24
#define GAP_BIG 8
#define GAP_SMALL 4
#define TOP_H s_top
#define GAP s_gap
#define TABS 5
#define FIX_CARDS 14
#define SKY_MAX 96
#define BAR_MAX 80
#define TILE 256
#define MAX_TILES 96
#define MAX_UNDER 30
#define MAP_MARGIN 128
#define ZOOM_MIN 2
#define ZOOM_MAX 19
#define ZOOM_FIX 16
#define DRAG_PX 8
#define TRACK_MAX 36000
#define TRAIL_MAX 3000
#define STALE_MS 5000
#define EARTH_R 6371008.8

#define COL_BG 0x050b0d
#define COL_CARD 0x0a171a
#define COL_LINE 0x1d6b55
#define COL_TEXT 0x3dff93
#define COL_DIM 0x2a8a5e
#define COL_WHITE 0xeae6e6
#define COL_WARN 0xffc640
#define COL_BAD 0xff5050
#define COL_SEL 0x40e0ff
#define COL_GREY 0x6a7a7a
#define COL_RED 0xd9483f

extern const lv_image_dsc_t ak_rex_logo;

static const uint32_t SYS_COL[SYS_COUNT] = {0x3dff93, 0xff7a5c, 0x4aa8ff, 0xffc640, 0xd07aff, 0x40e0ff, 0xa8b0b0};
static const char *const TAB_NAMES[TABS] = {"FIX", "SKY", "SIGNAL", "MAP", "CONSOLE"};
static const char *const TAB_SHORT[TABS] = {"FIX", "SKY", "SIG", "MAP", "LOG"};
static const char *const CARD_KEYS[FIX_CARDS] = {"FIX", "LATITUDE", "LONGITUDE", "ALTITUDE", "SPEED", "COURSE", "SATELLITES",
	"DOP", "ACCURACY", "UTC", "CLOCK", "GRID", "RECEIVER", "TRACK"};

typedef struct {
	double lat;
	double lon;
} pt_t;

typedef struct {
	lv_obj_t *dot;
	lv_obj_t *label;
} skysat_t;

typedef struct {
	lv_obj_t *bar;
	lv_obj_t *val;
	lv_obj_t *name;
} sigbar_t;

static ui_config_t s_cfg;
static bool s_small;
static int s_top = TOP_BIG;
static int s_gap = GAP_BIG;
static int s_fix_step;
static int s_sky_dot = 28;
static int s_dot_r = 10;
static int s_head_len = 44;
static ui_snapshot_fn s_snapshot;
static gnss_t s_g;
static char s_src[200];
static bool s_live;
static int64_t s_now;
static lv_obj_t *s_main;
static lv_obj_t *s_about;
static int s_w;
static int s_h;
static int s_tab;
static lv_obj_t *s_tab_btn[TABS];
static lv_obj_t *s_page[TABS];
static lv_obj_t *s_badge;
static lv_obj_t *s_src_label;
static lv_obj_t *s_rec_btn;
static lv_obj_t *s_rec_label;

static lv_obj_t *s_card_val[FIX_CARDS];
static lv_obj_t *s_card_sub[FIX_CARDS];
static char s_clock_msg[64];
static int64_t s_clock_msg_ms;

static int s_sky_cx;
static int s_sky_cy;
static int s_sky_r;
static skysat_t s_sky[SKY_MAX];
static lv_obj_t *s_legend_dot[SYS_COUNT];
static lv_obj_t *s_legend_txt[SYS_COUNT];
static lv_obj_t *s_sky_sum;

static sigbar_t s_bars[BAR_MAX];
static lv_obj_t *s_sig_note;
static int s_sig_x0;
static int s_sig_y0;
static int s_sig_w;
static int s_sig_h;

static lv_obj_t *s_world;
static lv_obj_t *s_tiles[MAX_TILES];
static lv_obj_t *s_under[MAX_UNDER];
static lv_obj_t *s_trail;
static lv_obj_t *s_acc;
static lv_obj_t *s_head;
static lv_obj_t *s_dot;
static lv_obj_t *s_map_info;
static lv_obj_t *s_credit;
static lv_obj_t *s_recentre;
static int s_mw;
static int s_mh;
static int s_mz = ZOOM_MIN;
static bool s_zoom_auto = true;
static double s_mlat;
static double s_mlon;
static bool s_follow = true;
static double s_cwx;
static double s_cwy;
static int s_laid_z = -1;
static double s_laid_lat = 999;
static double s_laid_lon = 999;
static unsigned s_laid_tiles;
static size_t s_laid_track = (size_t)-1;
static char s_style[64];
static int8_t s_zoom_have[ZOOM_MAX + 1];
static char s_map_note[80];
static bool s_drag_on;
static bool s_drag_moved;
static lv_point_t s_drag_from;
static lv_point_precise_t s_trail_pts[TRAIL_MAX];
static lv_point_precise_t s_head_pts[2];

static lv_obj_t *s_con_text;
static lv_obj_t *s_con_stats;
static lv_obj_t *s_con_pause;
static int s_con_lines;
static bool s_con_paused;
static uint32_t s_con_base;
static uint32_t s_con_shown = (uint32_t)-1;
static gnss_type_t s_rate_prev[GNSS_TYPES];
static int s_rate_nprev;
static int64_t s_rate_ms;
static char s_rate_text[400];
static uint32_t s_msgs_prev;
static int s_msg_rate;

static pt_t *s_track;
static size_t s_track_n;
static double s_track_m;
static pt_t s_dist_last;
static bool s_dist_have;
static uint32_t s_gen_seen;

static FILE *s_gpx;
static FILE *s_nmea;
static long s_gpx_tail;
static uint32_t s_rec_log;
static int64_t s_rec_start;
static unsigned s_rec_pts;
static char s_rec_name[600];

static void refresh(lv_timer_t *t);
static void layout(void);

static int64_t mono_ms(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void plain(lv_obj_t *o)
{
	lv_obj_set_scrollable(o, false);
	lv_obj_set_clickable(o, false);
}

static void label_text(lv_obj_t *l, const char *t)
{
	if (l && strcmp(lv_label_get_text(l), t) != 0)
		lv_label_set_text(l, t);
}

static void text_col(lv_obj_t *l, uint32_t c)
{
	if (l && lv_color_to_u32(lv_obj_get_style_text_color(l, 0)) != (lv_color_to_u32(lv_color_hex(c))))
		lv_obj_set_style_text_color(l, lv_color_hex(c), 0);
}

static lv_obj_t *text(lv_obj_t *parent, const lv_font_t *font, uint32_t colour)
{
	lv_obj_t *l = lv_label_create(parent);
	lv_obj_set_style_text_font(l, font, 0);
	lv_obj_set_style_text_color(l, lv_color_hex(colour), 0);
	lv_label_set_text(l, "");
	return l;
}

static void backing(lv_obj_t *l)
{
	lv_obj_set_style_bg_color(l, lv_color_hex(COL_BG), 0);
	lv_obj_set_style_bg_opa(l, LV_OPA_60, 0);
	lv_obj_set_style_pad_hor(l, 3, 0);
	lv_obj_set_style_pad_ver(l, 1, 0);
	lv_obj_set_style_radius(l, 3, 0);
}

static lv_obj_t *box(lv_obj_t *parent, int x, int y, int w, int h, uint32_t bg)
{
	lv_obj_t *o = lv_obj_create(parent);
	lv_obj_remove_style_all(o);
	lv_obj_set_pos(o, x, y);
	lv_obj_set_size(o, w, h);
	lv_obj_set_style_bg_color(o, lv_color_hex(bg), 0);
	lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
	plain(o);
	return o;
}

static lv_obj_t *button(lv_obj_t *parent, const char *label, int x, int y, int w, int h, lv_event_cb_t cb, void *ud)
{
	lv_obj_t *b = lv_button_create(parent);
	lv_obj_set_pos(b, x, y);
	lv_obj_set_size(b, w, h);
	lv_obj_set_style_bg_color(b, lv_color_hex(COL_CARD), 0);
	lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
	lv_obj_set_style_border_width(b, 1, 0);
	lv_obj_set_style_border_color(b, lv_color_hex(COL_LINE), 0);
	lv_obj_set_style_radius(b, 6, 0);
	lv_obj_set_style_shadow_width(b, 0, 0);
	lv_obj_set_style_pad_all(b, 0, 0);
	lv_obj_set_style_bg_color(b, lv_color_hex(COL_LINE), LV_STATE_PRESSED);
	lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, ud);
	lv_obj_t *l = text(b, &lv_font_montserrat_14, COL_TEXT);
	lv_label_set_text(l, label);
	lv_obj_center(l);
	return b;
}

static lv_obj_t *btn_label(lv_obj_t *b)
{
	return lv_obj_get_child(b, 0);
}

static bool is_dir(const char *path)
{
	struct stat st;
	return stat(path, &st) == 0 && S_ISDIR(st.st_mode);
}

static bool is_file(const char *path)
{
	struct stat st;
	return stat(path, &st) == 0 && S_ISREG(st.st_mode);
}

static void make_path(const char *path)
{
	char p[512];
	snprintf(p, sizeof(p), "%s", path);
	for (char *c = p + 1; *c; c++) {
		if (*c == '/') {
			*c = 0;
			mkdir(p, 0755);
			*c = '/';
		}
	}
	mkdir(p, 0755);
}

static bool data_fresh(void)
{
	return (s_g.stats.last_ms && s_now - s_g.stats.last_ms < STALE_MS);
}

static bool fix_ok(void)
{
	const gnss_fix_t *f = &s_g.fix;
	if (!f->have_pos || s_now - f->fix_ms > STALE_MS)
		return false;
	if (f->quality == 0)
		return false;
	if (f->status == 'V' && f->quality < 0)
		return false;
	if (f->mode == 1 && f->quality < 0)
		return false;
	return true;
}

static const char *quality_name(int q)
{
	switch (q) {
	case 1:
		return "GPS";
	case 2:
		return "DGPS";
	case 3:
		return "PPS";
	case 4:
		return "RTK FIXED";
	case 5:
		return "RTK FLOAT";
	case 6:
		return "DEAD RECKONING";
	case 7:
		return "MANUAL";
	case 8:
		return "SIMULATED";
	default:
		return NULL;
	}
}

static const char *compass(double deg)
{
	static const char *const pts[16] = {"N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE", "S", "SSW", "SW", "WSW", "W",
		"WNW", "NW", "NNW"};
	int i = (int)floor(fmod(deg + 11.25 + 360.0, 360.0) / 22.5);
	return pts[i & 15];
}

static void dms(double v, char pos, char neg, char *out, size_t n)
{
	char h = v < 0 ? neg : pos;
	v = fabs(v);
	int d = (int)v;
	double m = (v - d) * 60.0;
	int mi = (int)m;
	double s = (m - mi) * 60.0;
	if (s >= 59.995) {
		s = 0;
		mi++;
	}
	if (mi >= 60) {
		mi = 0;
		d++;
	}
	snprintf(out, n, "%d\xc2\xb0 %02d' %05.2f\" %c", d, mi, s, h);
}

static double haversine(pt_t a, pt_t b)
{
	double p1 = a.lat * M_PI / 180.0, p2 = b.lat * M_PI / 180.0;
	double dp = p2 - p1, dl = (b.lon - a.lon) * M_PI / 180.0;
	double h = sin(dp / 2) * sin(dp / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
	return 2.0 * EARTH_R * asin(sqrt(h > 1.0 ? 1.0 : h));
}

static void badge(char *out, size_t n, uint32_t *col)
{
	const gnss_fix_t *f = &s_g.fix;
	if (!data_fresh()) {
		snprintf(out, n, "NO DATA");
		*col = COL_GREY;
		return;
	}
	if (!fix_ok()) {
		snprintf(out, n, "NO FIX");
		*col = COL_BAD;
		return;
	}
	const char *q = quality_name(f->quality);
	bool d2 = f->mode == 2 || (f->mode != 3 && !f->have_alt);
	if (f->quality >= 2 && q)
		snprintf(out, n, "%s %s", d2 ? "2D" : "3D", q);
	else
		snprintf(out, n, "%s FIX", d2 ? "2D" : "3D");
	*col = d2 ? COL_WARN : COL_TEXT;
}

static void set_tab(int t)
{
	if (t == s_tab || t < 0 || t >= TABS)
		return;
	s_tab = t;
	for (int i = 0; i < TABS; i++) {
		lv_obj_set_hidden(s_page[i], i != s_tab);
		lv_obj_set_style_bg_color(s_tab_btn[i], lv_color_hex(i == s_tab ? COL_LINE : COL_CARD), 0);
		text_col(btn_label(s_tab_btn[i]), i == s_tab ? COL_WHITE : COL_TEXT);
	}
	s_laid_z = -1;
	s_con_shown = (uint32_t)-1;
	refresh(NULL);
}

static void tab_cb(lv_event_t *e)
{
	set_tab((int)(intptr_t)lv_event_get_user_data(e));
}

static void gpx_time(char *out, size_t n)
{
	const gnss_fix_t *f = &s_g.fix;
	out[0] = 0;
	if (!f->have_epoch)
		return;
	double e = f->epoch;
	time_t t = (time_t)e;
	struct tm tm;
	gmtime_r(&t, &tm);
	int cs = (int)lround((e - (double)t) * 100.0);
	if (cs > 99)
		cs = 99;
	snprintf(out, n, "<time>%04d-%02d-%02dT%02d:%02d:%02d.%02dZ</time>", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
		tm.tm_hour, tm.tm_min, tm.tm_sec, cs);
}

static void rec_stop(void)
{
	if (s_gpx)
		fclose(s_gpx);
	if (s_nmea)
		fclose(s_nmea);
	if (s_gpx || s_nmea)
		printf("gps-client: recording stopped, %u points in %s.gpx\n", s_rec_pts, s_rec_name);
	s_gpx = NULL;
	s_nmea = NULL;
}

static void rec_start(void)
{
	char stamp[32], path[640];
	struct tm tm;
	time_t t = s_g.fix.have_epoch && data_fresh() ? (time_t)s_g.fix.epoch : time(NULL);
	gmtime_r(&t, &tm);
	strftime(stamp, sizeof(stamp), "%Y%m%d-%H%M%S", &tm);
	make_path(s_cfg.tracks_dir);
	snprintf(s_rec_name, sizeof(s_rec_name), "%s/gps-%s", s_cfg.tracks_dir, stamp);
	snprintf(path, sizeof(path), "%s.gpx", s_rec_name);
	s_gpx = fopen(path, "w");
	if (!s_gpx) {
		fprintf(stderr, "gps-client: can't write %s\n", path);
		return;
	}
	snprintf(path, sizeof(path), "%s.nmea", s_rec_name);
	s_nmea = fopen(path, "w");
	fprintf(s_gpx,
		"<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
		"<gpx version=\"1.1\" creator=\"%s\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n"
		"<trk><name>gps-%s</name><trkseg>\n",
		s_cfg.app, stamp);
	s_gpx_tail = ftell(s_gpx);
	fprintf(s_gpx, "</trkseg></trk>\n</gpx>\n");
	fflush(s_gpx);
	s_rec_log = s_g.log_count;
	s_rec_start = s_now;
	s_rec_pts = 0;
	printf("gps-client: recording to %s.gpx and .nmea\n", s_rec_name);
}

static void rec_cb(lv_event_t *e)
{
	(void)e;
	if (s_gpx)
		rec_stop();
	else
		rec_start();
	refresh(NULL);
}

static void rec_point(void)
{
	const gnss_fix_t *f = &s_g.fix;
	char tm[64], extra[160] = "";
	gpx_time(tm, sizeof(tm));
	const char *fx = f->quality == 2 ? "dgps" : (f->mode == 2 ? "2d" : "3d");
	int k = 0;
	if (f->have_alt)
		k += snprintf(extra + k, sizeof(extra) - (size_t)k, "<ele>%.2f</ele>", f->alt_m);
	k += snprintf(extra + k, sizeof(extra) - (size_t)k, "%s<fix>%s</fix>", tm, fx);
	if (f->sats_used > 0)
		k += snprintf(extra + k, sizeof(extra) - (size_t)k, "<sat>%d</sat>", f->sats_used);
	if (f->hdop > 0)
		snprintf(extra + k, sizeof(extra) - (size_t)k, "<hdop>%.2f</hdop>", f->hdop);
	fseek(s_gpx, s_gpx_tail, SEEK_SET);
	fprintf(s_gpx, "<trkpt lat=\"%.7f\" lon=\"%.7f\">%s</trkpt>\n", f->lat, f->lon, extra);
	s_gpx_tail = ftell(s_gpx);
	fprintf(s_gpx, "</trkseg></trk>\n</gpx>\n");
	fflush(s_gpx);
	s_rec_pts++;
}

static void rec_log(void)
{
	if (!s_nmea)
		return;
	uint32_t from = s_rec_log;
	if (s_g.log_count - from > GNSS_LOG_LINES)
		from = s_g.log_count - GNSS_LOG_LINES;
	for (uint32_t i = from; i < s_g.log_count; i++) {
		const char *l = s_g.log[i % GNSS_LOG_LINES];
		if (l[0] == '$' || l[0] == '!')
			fprintf(s_nmea, "%s\r\n", l);
	}
	fflush(s_nmea);
	s_rec_log = s_g.log_count;
}

static void track_update(void)
{
	if (s_g.fix.gen == s_gen_seen)
		return;
	s_gen_seen = s_g.fix.gen;
	if (!fix_ok())
		return;
	pt_t p = {s_g.fix.lat, s_g.fix.lon};
	if (s_gpx)
		rec_point();
	if (!s_dist_have) {
		s_dist_last = p;
		s_dist_have = true;
	} else {
		double d = haversine(s_dist_last, p);
		double gate = s_g.fix.have_acc && s_g.fix.acc_h > 5.0 ? s_g.fix.acc_h : 5.0;
		if (d >= gate) {
			s_track_m += d;
			s_dist_last = p;
		}
	}
	if (!s_track)
		return;
	if (s_track_n && haversine(s_track[s_track_n - 1], p) < 2.0)
		return;
	if (s_track_n == TRACK_MAX) {
		memmove(s_track, s_track + TRACK_MAX / 10, sizeof(pt_t) * (TRACK_MAX - TRACK_MAX / 10));
		s_track_n -= TRACK_MAX / 10;
	}
	s_track[s_track_n++] = p;
}

static void clear_track_cb(lv_event_t *e)
{
	(void)e;
	s_track_n = 0;
	s_track_m = 0;
	s_dist_have = false;
	s_laid_track = (size_t)-1;
	refresh(NULL);
}

static void clock_cb(lv_event_t *e)
{
	(void)e;
	const gnss_fix_t *f = &s_g.fix;
	if (!s_live || !f->have_epoch || s_now - f->epoch_ms > STALE_MS || !fix_ok()) {
		snprintf(s_clock_msg, sizeof(s_clock_msg), "needs a live fix with the date");
	} else if (s_cfg.set_clock) {
		double epoch = f->epoch + (double)(mono_ms() - f->epoch_ms) / 1000.0;
		s_cfg.set_clock(epoch, s_clock_msg, sizeof(s_clock_msg));
	}
	s_clock_msg_ms = s_now;
	refresh(NULL);
}

static void about_close_cb(lv_event_t *e)
{
	(void)e;
	if (!s_about)
		return;
	lv_screen_load(s_main);
	lv_obj_delete_async(s_about);
	s_about = NULL;
}

static void about_cb(lv_event_t *e)
{
	(void)e;
	int w = s_w, h = s_h;
	s_about = lv_obj_create(NULL);
	lv_obj_set_style_bg_color(s_about, lv_color_hex(COL_BG), 0);
	lv_obj_set_style_bg_opa(s_about, LV_OPA_COVER, 0);
	lv_obj_set_scrollable(s_about, false);
	lv_obj_add_event_cb(s_about, about_close_cb, LV_EVENT_CLICKED, NULL);
	lv_obj_set_clickable(s_about, true);

	lv_obj_t *col = lv_obj_create(s_about);
	lv_obj_remove_style_all(col);
	lv_obj_set_size(col, w, LV_SIZE_CONTENT);
	lv_obj_set_flex_flow(col, LV_FLEX_FLOW_COLUMN);
	lv_obj_set_flex_align(col, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
	lv_obj_set_style_pad_row(col, s_small ? 2 : 10, 0);
	lv_obj_set_clickable(col, false);
	lv_obj_center(col);

	lv_obj_t *logo = lv_image_create(col);
	lv_image_set_src(logo, &ak_rex_logo);
	int lw = ak_rex_logo.header.w, lh = ak_rex_logo.header.h;
	int room_w = w - 40, room_h = s_small ? h - 72 : h - 200;
	int scale = 256;
	if (lw > room_w)
		scale = 256 * room_w / lw;
	if (lh * scale / 256 > room_h)
		scale = 256 * room_h / lh;
	if (scale < 64)
		scale = 64;
	if (scale != 256) {
		lv_image_set_scale(logo, (uint32_t)scale);
		lv_obj_set_size(logo, lw * scale / 256, lh * scale / 256);
		lv_image_set_inner_align(logo, LV_IMAGE_ALIGN_CENTER);
	}
	const lv_font_t *f1 = s_small ? &lv_font_montserrat_12 : &lv_font_montserrat_20;
	const lv_font_t *f2 = s_small ? &lv_font_montserrat_10 : &lv_font_montserrat_14;
	lv_obj_t *name = text(col, f1, COL_WHITE);
	lv_label_set_text(name, "AK-Rex");
	lv_obj_t *site = text(col, f1, COL_RED);
	lv_label_set_text(site, "ak-rex.com");
	lv_obj_t *app = text(col, f2, COL_DIM);
	lv_label_set_text(app, s_cfg.app);
	lv_obj_t *hint = text(col, f2, COL_DIM);
	lv_label_set_text(hint, s_small ? "1-5 tabs, R rec, +/- zoom, Q quit" : "tap anywhere or press a key to go back");
	lv_screen_load(s_about);
}

static void small_font(lv_obj_t *b, const lv_font_t *f)
{
	lv_obj_set_style_text_font(btn_label(b), f, 0);
	lv_obj_set_style_radius(b, 4, 0);
}

static void build_bar_small(void)
{
	int bw = 34, bh = TOP_H - 4;
	for (int i = 0; i < TABS; i++) {
		s_tab_btn[i] = button(s_main, TAB_SHORT[i], 2 + i * (bw + 2), 2, bw, bh, tab_cb, (void *)(intptr_t)i);
		small_font(s_tab_btn[i], &lv_font_montserrat_12);
		if (i == s_tab) {
			lv_obj_set_style_bg_color(s_tab_btn[i], lv_color_hex(COL_LINE), 0);
			text_col(btn_label(s_tab_btn[i]), COL_WHITE);
		}
	}
	int ab_w = 22, rec_w = 48;
	int ab_x = s_w - ab_w - 2, rec_x = ab_x - rec_w - 2;
	small_font(button(s_main, LV_SYMBOL_LIST, ab_x, 2, ab_w, bh, about_cb, NULL), &lv_font_montserrat_12);
	s_rec_btn = button(s_main, LV_SYMBOL_PLAY " REC", rec_x, 2, rec_w, bh, rec_cb, NULL);
	small_font(s_rec_btn, &lv_font_montserrat_12);
	s_rec_label = btn_label(s_rec_btn);
	int sx = 2 + TABS * (bw + 2) + 2;
	s_badge = text(s_main, &lv_font_montserrat_12, COL_GREY);
	lv_obj_set_pos(s_badge, sx, (TOP_H - 15) / 2);
	lv_obj_set_size(s_badge, rec_x - sx - 2, 16);
	lv_label_set_long_mode(s_badge, LV_LABEL_LONG_MODE_DOTS);
	s_src_label = NULL;
}

static void build_bar(void)
{
	lv_obj_t *bar = box(s_main, 0, 0, s_w, TOP_H, COL_BG);
	lv_obj_set_style_border_side(bar, LV_BORDER_SIDE_BOTTOM, 0);
	lv_obj_set_style_border_width(bar, 1, 0);
	lv_obj_set_style_border_color(bar, lv_color_hex(COL_LINE), 0);
	if (s_small) {
		build_bar_small();
		return;
	}
	int bw = (s_w * 52 / 100) / TABS;
	if (bw > 116)
		bw = 116;
	if (bw < 56)
		bw = 56;
	for (int i = 0; i < TABS; i++) {
		s_tab_btn[i] = button(s_main, TAB_NAMES[i], 6 + i * (bw + 4), 6, bw, TOP_H - 12, tab_cb, (void *)(intptr_t)i);
		if (bw < 80)
			lv_obj_set_style_text_font(btn_label(s_tab_btn[i]), &lv_font_montserrat_12, 0);
		if (i == s_tab) {
			lv_obj_set_style_bg_color(s_tab_btn[i], lv_color_hex(COL_LINE), 0);
			text_col(btn_label(s_tab_btn[i]), COL_WHITE);
		}
	}
	int ab_w = 40, rec_w = 86;
	int ab_x = s_w - ab_w - 6, rec_x = ab_x - rec_w - 6;
	button(s_main, LV_SYMBOL_LIST, ab_x, 6, ab_w, TOP_H - 12, about_cb, NULL);
	s_rec_btn = button(s_main, LV_SYMBOL_PLAY "  REC", rec_x, 6, rec_w, TOP_H - 12, rec_cb, NULL);
	s_rec_label = btn_label(s_rec_btn);
	int sx = 6 + TABS * (bw + 4) + 6;
	int sw = rec_x - sx - 8;
	if (sw < 40)
		sw = 40;
	s_badge = text(s_main, &lv_font_montserrat_16, COL_GREY);
	lv_obj_set_pos(s_badge, sx, 4);
	lv_obj_set_size(s_badge, sw, 20);
	lv_label_set_long_mode(s_badge, LV_LABEL_LONG_MODE_DOTS);
	s_src_label = text(s_main, &lv_font_montserrat_12, COL_DIM);
	lv_obj_set_pos(s_src_label, sx, 26);
	lv_obj_set_size(s_src_label, sw, 16);
	lv_label_set_long_mode(s_src_label, LV_LABEL_LONG_MODE_DOTS);
}

static lv_obj_t *new_page(int i)
{
	lv_obj_t *p = box(s_main, 0, TOP_H, s_w, s_h - TOP_H, COL_BG);
	lv_obj_set_hidden(p, i != s_tab);
	s_page[i] = p;
	return p;
}

static void build_fix_small(lv_obj_t *p)
{
	int cols = 2, ch = 44;
	int cw = (s_w - GAP * (cols + 1)) / cols;
	s_fix_step = ch + GAP;
	lv_obj_set_scrollable(p, true);
	lv_obj_set_scroll_dir(p, LV_DIR_VER);
	for (int i = 0; i < FIX_CARDS; i++) {
		int cx = GAP + (i % cols) * (cw + GAP), cy = GAP + (i / cols) * (ch + GAP);
		lv_obj_t *c = box(p, cx, cy, cw, ch, COL_CARD);
		lv_obj_set_style_radius(c, 5, 0);
		lv_obj_set_style_border_width(c, 1, 0);
		lv_obj_set_style_border_color(c, lv_color_hex(COL_LINE), 0);
		lv_obj_set_style_border_opa(c, LV_OPA_50, 0);
		lv_obj_t *k = text(c, &lv_font_montserrat_10, COL_DIM);
		lv_label_set_text(k, CARD_KEYS[i]);
		lv_obj_set_pos(k, 6, 2);
		s_card_val[i] = text(c, &lv_font_montserrat_14, COL_TEXT);
		lv_obj_set_pos(s_card_val[i], 6, 13);
		lv_obj_set_size(s_card_val[i], cw - 12, 17);
		lv_label_set_long_mode(s_card_val[i], LV_LABEL_LONG_MODE_DOTS);
		s_card_sub[i] = text(c, &lv_font_montserrat_10, COL_DIM);
		lv_obj_set_pos(s_card_sub[i], 6, 30);
		lv_obj_set_size(s_card_sub[i], cw - 12, 12);
		lv_label_set_long_mode(s_card_sub[i], LV_LABEL_LONG_MODE_DOTS);
		if (i == 10)
			small_font(button(c, "SET", cw - 38, 2, 34, 14, clock_cb, NULL), &lv_font_montserrat_10);
		if (i == 13)
			small_font(button(c, "CLEAR", cw - 42, 2, 38, 14, clear_track_cb, NULL), &lv_font_montserrat_10);
	}
}

static void build_fix(void)
{
	lv_obj_t *p = new_page(0);
	if (s_small) {
		build_fix_small(p);
		return;
	}
	int ph = s_h - TOP_H;
	int cols = s_w / 300;
	if (cols < 2)
		cols = 2;
	if (cols > 5)
		cols = 5;
	int rows = (FIX_CARDS + cols - 1) / cols;
	int cw = (s_w - GAP * (cols + 1)) / cols;
	int ch = (ph - GAP * (rows + 1)) / rows;
	if (ch < 78) {
		ch = 78;
		lv_obj_set_scrollable(p, true);
		lv_obj_set_scroll_dir(p, LV_DIR_VER);
	}
	s_fix_step = ch + GAP;
	const lv_font_t *big = ch >= 140 ? &lv_font_montserrat_32 : ch >= 104 ? &lv_font_montserrat_24 : &lv_font_montserrat_20;
	for (int i = 0; i < FIX_CARDS; i++) {
		int cx = GAP + (i % cols) * (cw + GAP), cy = GAP + (i / cols) * (ch + GAP);
		lv_obj_t *c = box(p, cx, cy, cw, ch, COL_CARD);
		lv_obj_set_style_radius(c, 8, 0);
		lv_obj_set_style_border_width(c, 1, 0);
		lv_obj_set_style_border_color(c, lv_color_hex(COL_LINE), 0);
		lv_obj_set_style_border_opa(c, LV_OPA_50, 0);
		lv_obj_t *k = text(c, &lv_font_montserrat_12, COL_DIM);
		lv_label_set_text(k, CARD_KEYS[i]);
		lv_obj_set_pos(k, 10, 6);
		s_card_val[i] = text(c, big, COL_TEXT);
		lv_obj_set_pos(s_card_val[i], 10, 22 + (ch - 78) / 4);
		lv_obj_set_size(s_card_val[i], cw - 20, lv_font_get_line_height(big) + 2);
		lv_label_set_long_mode(s_card_val[i], LV_LABEL_LONG_MODE_DOTS);
		s_card_sub[i] = text(c, &lv_font_montserrat_14, COL_DIM);
		lv_obj_set_pos(s_card_sub[i], 10, ch - 24);
		lv_obj_set_size(s_card_sub[i], cw - 20, 18);
		lv_label_set_long_mode(s_card_sub[i], LV_LABEL_LONG_MODE_DOTS);
		if (i == 10)
			button(c, "SET", cw - 70, 6, 62, 26, clock_cb, NULL);
		if (i == 13)
			button(c, "CLEAR", cw - 80, 6, 72, 26, clear_track_cb, NULL);
	}
}

static void build_sky(void)
{
	lv_obj_t *p = new_page(1);
	int ph = s_h - TOP_H;
	int side = ph - 2 * GAP;
	if (side > s_w * 62 / 100)
		side = s_w * 62 / 100;
	bool tall = s_w < s_h && !s_small;
	if (tall)
		side = s_w - 2 * GAP;
	const lv_font_t *fs = s_small ? &lv_font_montserrat_10 : &lv_font_montserrat_12;
	const lv_font_t *fl = s_small ? &lv_font_montserrat_10 : &lv_font_montserrat_16;
	int edge = s_small ? 12 : 18, row = s_small ? 15 : 30, ldot = s_small ? 8 : 16;
	s_sky_dot = s_small ? 18 : 28;
	s_sky_r = side / 2 - edge;
	s_sky_cx = GAP + side / 2;
	s_sky_cy = GAP + side / 2;
	lv_obj_t *plot = box(p, GAP, GAP, side, side, COL_BG);
	(void)plot;
	for (int i = 0; i < 3; i++) {
		int r = s_sky_r * (3 - i) / 3;
		lv_obj_t *ring = lv_obj_create(p);
		lv_obj_remove_style_all(ring);
		lv_obj_set_size(ring, 2 * r, 2 * r);
		lv_obj_set_pos(ring, s_sky_cx - r, s_sky_cy - r);
		lv_obj_set_style_radius(ring, LV_RADIUS_CIRCLE, 0);
		lv_obj_set_style_border_width(ring, i == 0 ? 2 : 1, 0);
		lv_obj_set_style_border_color(ring, lv_color_hex(COL_LINE), 0);
		if (i == 0) {
			lv_obj_set_style_bg_color(ring, lv_color_hex(0x07141a), 0);
			lv_obj_set_style_bg_opa(ring, LV_OPA_COVER, 0);
		}
		plain(ring);
		if (i > 0) {
			lv_obj_t *l = text(p, fs, COL_DIM);
			lv_label_set_text(l, i == 1 ? "30\xc2\xb0" : "60\xc2\xb0");
			lv_obj_set_pos(l, s_sky_cx + 4, s_sky_cy - r - (s_small ? 12 : 16));
		}
	}
	static lv_point_precise_t ax[2][2];
	ax[0][0].x = s_sky_cx - s_sky_r;
	ax[0][0].y = s_sky_cy;
	ax[0][1].x = s_sky_cx + s_sky_r;
	ax[0][1].y = s_sky_cy;
	ax[1][0].x = s_sky_cx;
	ax[1][0].y = s_sky_cy - s_sky_r;
	ax[1][1].x = s_sky_cx;
	ax[1][1].y = s_sky_cy + s_sky_r;
	for (int i = 0; i < 2; i++) {
		lv_obj_t *l = lv_line_create(p);
		lv_line_set_points(l, ax[i], 2);
		lv_obj_set_style_line_color(l, lv_color_hex(COL_LINE), 0);
		lv_obj_set_style_line_width(l, 1, 0);
		lv_obj_set_style_line_opa(l, LV_OPA_60, 0);
		plain(l);
	}
	static const char *const nesw[4] = {"N", "E", "S", "W"};
	for (int i = 0; i < 4; i++) {
		lv_obj_t *l = text(p, s_small ? &lv_font_montserrat_12 : &lv_font_montserrat_16, COL_TEXT);
		lv_label_set_text(l, nesw[i]);
		int dx = i == 1 ? 1 : i == 3 ? -1 : 0, dy = i == 0 ? -1 : i == 2 ? 1 : 0;
		int off = s_small ? 6 : 9;
		lv_obj_set_pos(l, s_sky_cx + dx * (s_sky_r + off) - (s_small ? 4 : 6), s_sky_cy + dy * (s_sky_r + off) - off);
	}
	for (int i = 0; i < SKY_MAX; i++) {
		lv_obj_t *d = lv_obj_create(p);
		lv_obj_remove_style_all(d);
		lv_obj_set_size(d, s_sky_dot, s_sky_dot);
		lv_obj_set_style_radius(d, LV_RADIUS_CIRCLE, 0);
		lv_obj_set_style_border_width(d, s_small ? 1 : 2, 0);
		lv_obj_set_style_bg_opa(d, LV_OPA_COVER, 0);
		plain(d);
		lv_obj_set_hidden(d, true);
		lv_obj_t *l = text(d, s_small ? &lv_font_montserrat_10 : &lv_font_montserrat_12, COL_BG);
		lv_obj_center(l);
		s_sky[i].dot = d;
		s_sky[i].label = l;
	}
	int lx = tall ? GAP : GAP * 3 + side, ly = tall ? side + 2 * GAP : GAP * 2;
	if (s_small)
		ly = GAP;
	lv_obj_t *h = text(p, fl, COL_WHITE);
	lv_label_set_text(h, s_small ? "SYSTEM     USED / VIEW   C/N0" : "SYSTEM        USED / IN VIEW   C/N0");
	lv_obj_set_pos(h, lx, ly);
	for (int s = 0; s < SYS_COUNT; s++) {
		int y = ly + row + s * row;
		s_legend_dot[s] = lv_obj_create(p);
		lv_obj_remove_style_all(s_legend_dot[s]);
		lv_obj_set_size(s_legend_dot[s], ldot, ldot);
		lv_obj_set_pos(s_legend_dot[s], lx, y + (s_small ? 3 : 2));
		lv_obj_set_style_radius(s_legend_dot[s], LV_RADIUS_CIRCLE, 0);
		lv_obj_set_style_bg_color(s_legend_dot[s], lv_color_hex(SYS_COL[s]), 0);
		lv_obj_set_style_bg_opa(s_legend_dot[s], LV_OPA_COVER, 0);
		plain(s_legend_dot[s]);
		s_legend_txt[s] = text(p, fl, SYS_COL[s]);
		lv_obj_set_pos(s_legend_txt[s], lx + (s_small ? 13 : 26), y);
	}
	s_sky_sum = text(p, s_small ? &lv_font_montserrat_10 : &lv_font_montserrat_14, COL_DIM);
	lv_obj_set_pos(s_sky_sum, lx, ly + row + SYS_COUNT * row + (s_small ? 2 : 10));
	lv_obj_set_width(s_sky_sum, s_w - lx - GAP);
	lv_label_set_long_mode(s_sky_sum, s_small ? LV_LABEL_LONG_MODE_DOTS : LV_LABEL_LONG_MODE_WRAP);
}

static void build_signal(void)
{
	lv_obj_t *p = new_page(2);
	int ph = s_h - TOP_H;
	const lv_font_t *fs = s_small ? &lv_font_montserrat_10 : &lv_font_montserrat_12;
	s_sig_x0 = s_small ? 20 : 44;
	s_sig_y0 = s_small ? 18 : 40;
	s_sig_w = s_w - s_sig_x0 - GAP * 2;
	s_sig_h = ph - s_sig_y0 - (s_small ? 16 : 44);
	s_sig_note = text(p, s_small ? &lv_font_montserrat_10 : &lv_font_montserrat_14, COL_DIM);
	lv_obj_set_pos(s_sig_note, GAP * 2, s_small ? 2 : 10);
	for (int db = 0; db <= 60; db += 10) {
		int y = s_sig_y0 + s_sig_h - s_sig_h * db / 60;
		lv_obj_t *gl = box(p, s_sig_x0, y, s_sig_w, 1, COL_LINE);
		lv_obj_set_style_bg_opa(gl, db == 0 ? LV_OPA_COVER : LV_OPA_40, 0);
		lv_obj_t *l = text(p, fs, COL_DIM);
		char b[8];
		snprintf(b, sizeof(b), "%d", db);
		lv_label_set_text(l, b);
		lv_obj_set_pos(l, s_small ? 4 : 12, y - (s_small ? 6 : 8));
	}
	for (int i = 0; i < BAR_MAX; i++) {
		s_bars[i].bar = box(p, 0, 0, 10, 10, COL_TEXT);
		lv_obj_set_style_radius(s_bars[i].bar, 3, 0);
		lv_obj_set_hidden(s_bars[i].bar, true);
		s_bars[i].val = text(p, fs, COL_WHITE);
		lv_obj_set_hidden(s_bars[i].val, true);
		s_bars[i].name = text(p, fs, COL_TEXT);
		lv_obj_set_hidden(s_bars[i].name, true);
	}
}

static bool can_fetch(const char *style)
{
	return s_cfg.tile_want && s_cfg.tile_source && style[0] && s_cfg.tile_source(style);
}

static bool make_style(const char *style)
{
	char path[600];
	if (!can_fetch(style))
		return false;
	make_path(s_cfg.maps_dir);
	snprintf(path, sizeof(path), "%s/%s", s_cfg.maps_dir, style);
	mkdir(path, 0755);
	if (!is_dir(path))
		return false;
	snprintf(s_style, sizeof(s_style), "%s", style);
	printf("gps-client: made %s, map tiles will download as needed\n", path);
	return true;
}

static void scan_zooms(void)
{
	char path[600];
	for (int z = 0; z <= ZOOM_MAX; z++) {
		snprintf(path, sizeof(path), "%s/%s/%d", s_cfg.maps_dir, s_style, z);
		s_zoom_have[z] = is_dir(path) ? 1 : 0;
	}
}

static void find_style(void)
{
	char path[600];
	s_style[0] = 0;
	memset(s_zoom_have, 0, sizeof(s_zoom_have));
	snprintf(path, sizeof(path), "%s/%s", s_cfg.maps_dir, s_cfg.style);
	if (s_cfg.style[0] && is_dir(path))
		snprintf(s_style, sizeof(s_style), "%s", s_cfg.style);
	else if (s_cfg.style[0])
		make_style(s_cfg.style);
	if (!s_style[0]) {
		DIR *d = opendir(s_cfg.maps_dir);
		struct dirent *e;
		while (d && (e = readdir(d)) != NULL) {
			if (e->d_name[0] == '.' || strlen(e->d_name) >= sizeof(s_style))
				continue;
			snprintf(path, sizeof(path), "%s/%s", s_cfg.maps_dir, e->d_name);
			if (is_dir(path)) {
				snprintf(s_style, sizeof(s_style), "%s", e->d_name);
				break;
			}
		}
		if (d)
			closedir(d);
	}
	if (!s_style[0] && !make_style("osm")) {
		printf("gps-client: no map styles in %s, no map\n", s_cfg.maps_dir);
		return;
	}
	scan_zooms();
	printf("gps-client: map style '%s' in %s\n", s_style, s_cfg.maps_dir);
}

static const char *credit_for(const char *style)
{
	if (s_cfg.tile_carto && s_cfg.tile_carto(style))
		return "(c) OpenStreetMap contributors, (c) CARTO";
	if (strstr(style, "atlas") || strstr(style, "outdoor"))
		return "Maps (c) Thunderforest, data (c) OpenStreetMap";
	if (strcmp(style, "dark-matter-brown") == 0 || strcmp(style, "positron") == 0)
		return "Maps (c) Geoapify, data (c) OpenStreetMap";
	if (strstr(style, "dark-matter") || strstr(style, "positron"))
		return "Style (c) CARTO, data (c) OpenStreetMap";
	return "Map data (c) OpenStreetMap contributors";
}

static void world_px(double lat, double lon, int z, double *x, double *y)
{
	double n = TILE * pow(2.0, z);
	double r = lat * M_PI / 180.0;
	if (r > 1.4844)
		r = 1.4844;
	if (r < -1.4844)
		r = -1.4844;
	*x = (lon + 180.0) / 360.0 * n;
	*y = (1.0 - asinh(tan(r)) / M_PI) / 2.0 * n;
}

static void world_ll(double x, double y, int z, double *lat, double *lon)
{
	double n = TILE * pow(2.0, z);
	*lon = x / n * 360.0 - 180.0;
	*lat = atan(sinh(M_PI * (1.0 - 2.0 * y / n))) * 180.0 / M_PI;
}

static void local_px(double lat, double lon, double *x, double *y)
{
	double wx, wy;
	world_px(lat, lon, s_mz, &wx, &wy);
	double n = TILE * pow(2.0, s_mz);
	double dx = wx - s_cwx;
	if (dx > n / 2)
		dx -= n;
	if (dx < -n / 2)
		dx += n;
	*x = MAP_MARGIN + s_mw / 2.0 + dx;
	*y = MAP_MARGIN + s_mh / 2.0 + (wy - s_cwy);
}

static int place_tiles(lv_obj_t **pool, int pool_n, int zt, int *missing)
{
	char path[640];
	int used = 0;
	double k = pow(2.0, s_mz - zt);
	int n = 1 << zt;
	double hw = (s_mw / 2.0 + MAP_MARGIN) / k, hh = (s_mh / 2.0 + MAP_MARGIN) / k;
	int tx0 = (int)floor((s_cwx / k - hw) / TILE), tx1 = (int)floor((s_cwx / k + hw) / TILE);
	int ty0 = (int)floor((s_cwy / k - hh) / TILE), ty1 = (int)floor((s_cwy / k + hh) / TILE);
	*missing = 0;
	for (int ty = ty0; ty <= ty1; ty++) {
		if (ty < 0 || ty >= n)
			continue;
		for (int tx = tx0; tx <= tx1 && used < pool_n; tx++) {
			int wx = ((tx % n) + n) % n;
			snprintf(path, sizeof(path), "%s/%s/%d/%d/%d.png", s_cfg.maps_dir, s_style, zt, wx, ty);
			if (!is_file(path)) {
				(*missing)++;
				continue;
			}
			lv_obj_t *img = pool[used++];
			snprintf(path, sizeof(path), "S:%s/%s/%d/%d/%d.png", s_cfg.maps_dir, s_style, zt, wx, ty);
			lv_image_set_src(img, path);
			lv_image_set_scale(img, (uint32_t)(LV_SCALE_NONE * k));
			lv_obj_set_pos(img, (int32_t)lround(MAP_MARGIN + s_mw / 2.0 + tx * TILE * k - s_cwx),
				(int32_t)lround(MAP_MARGIN + s_mh / 2.0 + ty * TILE * k - s_cwy));
			lv_obj_set_hidden(img, false);
		}
	}
	for (int i = used; i < pool_n; i++)
		lv_obj_set_hidden(pool[i], true);
	return used;
}

static int request_view(void)
{
	char path[640];
	int asked = 0;
	if (!can_fetch(s_style))
		return 0;
	int z = s_mz, n = 1 << z;
	double hw = s_mw / 2.0 + MAP_MARGIN, hh = s_mh / 2.0 + MAP_MARGIN;
	int tx0 = (int)floor((s_cwx - hw) / TILE), tx1 = (int)floor((s_cwx + hw) / TILE);
	int ty0 = (int)floor((s_cwy - hh) / TILE), ty1 = (int)floor((s_cwy + hh) / TILE);
	for (int ty = ty1; ty >= ty0; ty--) {
		if (ty < 0 || ty >= n)
			continue;
		for (int tx = tx0; tx <= tx1; tx++) {
			int wx = ((tx % n) + n) % n;
			snprintf(path, sizeof(path), "%s/%s/%d/%d/%d.png", s_cfg.maps_dir, s_style, z, wx, ty);
			if (!is_file(path))
				asked++;
			s_cfg.tile_want(s_style, z, wx, ty);
		}
	}
	return asked;
}

static void layout_tiles(void)
{
	int asked = 0, got = 0, missing = 0;
	bool drawn = false;
	s_map_note[0] = 0;
	if (s_style[0]) {
		scan_zooms();
		asked = request_view();
		int zt = s_mz;
		while (zt > 0 && s_zoom_have[zt] != 1)
			zt--;
		if (s_zoom_have[zt] == 1) {
			got = place_tiles(s_tiles, MAX_TILES, zt, &missing);
			int zu = zt - 1;
			while (zu >= 0 && s_zoom_have[zu] != 1)
				zu--;
			int um = 0;
			if (missing && zu >= 0 && zt - zu <= 2)
				place_tiles(s_under, MAX_UNDER, zu, &um);
			else
				for (int i = 0; i < MAX_UNDER; i++)
					lv_obj_set_hidden(s_under[i], true);
			drawn = true;
			if (zt != s_mz)
				snprintf(s_map_note, sizeof(s_map_note), "z%d stretched%s", zt, asked ? ", downloading" : "");
			else if (asked)
				snprintf(s_map_note, sizeof(s_map_note), "%d/%d tiles, downloading", got, got + missing);
		} else if (asked) {
			snprintf(s_map_note, sizeof(s_map_note), "downloading tiles");
		}
		label_text(s_credit, credit_for(s_style));
	} else {
		snprintf(s_map_note, sizeof(s_map_note), "no map tiles");
		label_text(s_credit, "");
	}
	if (!drawn) {
		for (int i = 0; i < MAX_TILES; i++)
			lv_obj_set_hidden(s_tiles[i], true);
		for (int i = 0; i < MAX_UNDER; i++)
			lv_obj_set_hidden(s_under[i], true);
	}
}

static void layout_trail(void)
{
	int n = 0;
	double lx = 1e9, ly = 1e9;
	for (size_t i = s_track_n; i-- > 0 && n < TRAIL_MAX;) {
		double x, y;
		local_px(s_track[i].lat, s_track[i].lon, &x, &y);
		if (fabs(x - lx) < 2.0 && fabs(y - ly) < 2.0)
			continue;
		s_trail_pts[n].x = (lv_value_precise_t)x;
		s_trail_pts[n].y = (lv_value_precise_t)y;
		lx = x;
		ly = y;
		n++;
	}
	for (int i = 0; i < n / 2; i++) {
		lv_point_precise_t t = s_trail_pts[i];
		s_trail_pts[i] = s_trail_pts[n - 1 - i];
		s_trail_pts[n - 1 - i] = t;
	}
	lv_line_set_points(s_trail, s_trail_pts, (uint32_t)n);
	lv_obj_set_hidden(s_trail, n < 2);
}

static void zoom_by(int steps)
{
	int z = s_mz + steps;
	if (z < ZOOM_MIN)
		z = ZOOM_MIN;
	if (z > ZOOM_MAX)
		z = ZOOM_MAX;
	s_mz = z;
	s_zoom_auto = false;
	refresh(NULL);
}

static void zoom_cb(lv_event_t *e)
{
	zoom_by((int)(intptr_t)lv_event_get_user_data(e));
}

void ui_wheel(int steps, int32_t x, int32_t y)
{
	if (!steps || (s_tab != 0 && s_tab != 3) || !s_page[s_tab] || s_drag_on || lv_screen_active() != s_main)
		return;
	lv_area_t a;
	lv_obj_get_coords(s_page[s_tab], &a);
	if (x < a.x1 || x > a.x2 || y < a.y1 || y > a.y2)
		return;
	if (s_tab == 0)
		lv_obj_scroll_by_bounded(s_page[0], 0, steps * s_fix_step, LV_ANIM_ON);
	else
		zoom_by(steps);
}

static void recentre_cb(lv_event_t *e)
{
	(void)e;
	s_follow = true;
	lv_obj_set_hidden(s_recentre, true);
	refresh(NULL);
}

static void page_point(lv_point_t *p)
{
	lv_area_t a;
	lv_indev_get_point(lv_indev_active(), p);
	lv_obj_get_coords(s_page[3], &a);
	p->x -= a.x1;
	p->y -= a.y1;
}

static void view_shift(double sx, double sy);

static void map_drag_cb(lv_event_t *e)
{
	lv_event_code_t code = lv_event_get_code(e);
	lv_point_t p;
	if (code == LV_EVENT_PRESSED) {
		page_point(&s_drag_from);
		s_drag_on = true;
		s_drag_moved = false;
		return;
	}
	if (!s_drag_on)
		return;
	page_point(&p);
	int32_t dx = p.x - s_drag_from.x, dy = p.y - s_drag_from.y;
	if (code == LV_EVENT_PRESSING) {
		if (!s_drag_moved && dx * dx + dy * dy < DRAG_PX * DRAG_PX)
			return;
		s_drag_moved = true;
		lv_obj_set_pos(s_world, dx - MAP_MARGIN, dy - MAP_MARGIN);
		return;
	}
	s_drag_on = false;
	if (!s_drag_moved)
		return;
	lv_obj_set_pos(s_world, -MAP_MARGIN, -MAP_MARGIN);
	view_shift(-dx, -dy);
}

static void view_shift(double sx, double sy)
{
	double lat, lon;
	world_ll(s_cwx + sx, s_cwy + sy, s_mz, &lat, &lon);
	if (lat > 85.0)
		lat = 85.0;
	if (lat < -85.0)
		lat = -85.0;
	while (lon > 180.0)
		lon -= 360.0;
	while (lon < -180.0)
		lon += 360.0;
	s_mlat = lat;
	s_mlon = lon;
	s_follow = false;
	lv_obj_set_hidden(s_recentre, false);
	refresh(NULL);
}

static void build_map(void)
{
	lv_obj_t *p = new_page(3);
	s_mw = s_w;
	s_mh = s_h - TOP_H;
	lv_obj_set_clickable(p, true);
	lv_obj_add_event_cb(p, map_drag_cb, LV_EVENT_PRESSED, NULL);
	lv_obj_add_event_cb(p, map_drag_cb, LV_EVENT_PRESSING, NULL);
	lv_obj_add_event_cb(p, map_drag_cb, LV_EVENT_RELEASED, NULL);
	lv_obj_add_event_cb(p, map_drag_cb, LV_EVENT_PRESS_LOST, NULL);
	s_world = lv_obj_create(p);
	lv_obj_remove_style_all(s_world);
	lv_obj_set_size(s_world, s_mw + 2 * MAP_MARGIN, s_mh + 2 * MAP_MARGIN);
	lv_obj_set_pos(s_world, -MAP_MARGIN, -MAP_MARGIN);
	plain(s_world);
	for (int i = 0; i < MAX_UNDER; i++) {
		s_under[i] = lv_image_create(s_world);
		lv_image_set_pivot(s_under[i], 0, 0);
		lv_obj_set_hidden(s_under[i], true);
		plain(s_under[i]);
	}
	for (int i = 0; i < MAX_TILES; i++) {
		s_tiles[i] = lv_image_create(s_world);
		lv_image_set_pivot(s_tiles[i], 0, 0);
		lv_obj_set_hidden(s_tiles[i], true);
		plain(s_tiles[i]);
	}
	s_trail = lv_line_create(s_world);
	lv_obj_set_size(s_trail, s_mw + 2 * MAP_MARGIN, s_mh + 2 * MAP_MARGIN);
	lv_obj_set_style_line_color(s_trail, lv_color_hex(0xff3d9a), 0);
	lv_obj_set_style_line_width(s_trail, s_small ? 3 : 4, 0);
	lv_obj_set_style_line_rounded(s_trail, true, 0);
	lv_obj_set_style_line_opa(s_trail, LV_OPA_90, 0);
	lv_obj_set_hidden(s_trail, true);
	plain(s_trail);
	s_acc = lv_obj_create(s_world);
	lv_obj_remove_style_all(s_acc);
	lv_obj_set_style_radius(s_acc, LV_RADIUS_CIRCLE, 0);
	lv_obj_set_style_bg_color(s_acc, lv_color_hex(COL_SEL), 0);
	lv_obj_set_style_bg_opa(s_acc, LV_OPA_20, 0);
	lv_obj_set_style_border_width(s_acc, 1, 0);
	lv_obj_set_style_border_color(s_acc, lv_color_hex(COL_SEL), 0);
	lv_obj_set_style_border_opa(s_acc, LV_OPA_60, 0);
	lv_obj_set_hidden(s_acc, true);
	plain(s_acc);
	s_head = lv_line_create(s_world);
	lv_obj_set_size(s_head, s_mw + 2 * MAP_MARGIN, s_mh + 2 * MAP_MARGIN);
	lv_obj_set_style_line_color(s_head, lv_color_hex(COL_SEL), 0);
	lv_obj_set_style_line_width(s_head, s_small ? 3 : 4, 0);
	lv_obj_set_style_line_rounded(s_head, true, 0);
	lv_obj_set_hidden(s_head, true);
	plain(s_head);
	s_dot = lv_obj_create(s_world);
	lv_obj_remove_style_all(s_dot);
	s_dot_r = s_small ? 7 : 10;
	s_head_len = s_small ? 28 : 44;
	lv_obj_set_size(s_dot, 2 * s_dot_r, 2 * s_dot_r);
	lv_obj_set_style_radius(s_dot, LV_RADIUS_CIRCLE, 0);
	lv_obj_set_style_bg_color(s_dot, lv_color_hex(COL_SEL), 0);
	lv_obj_set_style_bg_opa(s_dot, LV_OPA_COVER, 0);
	lv_obj_set_style_border_width(s_dot, s_small ? 2 : 3, 0);
	lv_obj_set_style_border_color(s_dot, lv_color_hex(COL_WHITE), 0);
	lv_obj_set_hidden(s_dot, true);
	plain(s_dot);

	if (s_small) {
		small_font(button(p, "+", GAP, GAP, 24, 20, zoom_cb, (void *)(intptr_t)1), &lv_font_montserrat_14);
		small_font(button(p, "-", GAP, GAP + 24, 24, 20, zoom_cb, (void *)(intptr_t)-1), &lv_font_montserrat_14);
		s_recentre = button(p, "CENTRE", GAP, GAP + 48, 52, 20, recentre_cb, NULL);
		small_font(s_recentre, &lv_font_montserrat_10);
		lv_obj_set_hidden(s_recentre, s_follow);
		s_map_info = text(p, &lv_font_montserrat_10, COL_TEXT);
		backing(s_map_info);
		lv_obj_set_pos(s_map_info, GAP, s_mh - 18);
		s_credit = text(p, &lv_font_montserrat_10, COL_TEXT);
		backing(s_credit);
		lv_obj_align(s_credit, LV_ALIGN_TOP_RIGHT, -GAP, GAP);
		s_laid_z = -1;
		s_laid_track = (size_t)-1;
		return;
	}
	button(p, "ZOOM +", GAP, GAP, 96, 38, zoom_cb, (void *)(intptr_t)1);
	button(p, "ZOOM -", GAP, GAP + 44, 96, 38, zoom_cb, (void *)(intptr_t)-1);
	s_recentre = button(p, "RE-CENTRE", GAP, GAP + 88, 120, 38, recentre_cb, NULL);
	lv_obj_set_hidden(s_recentre, s_follow);
	button(p, "CLEAR TRAIL", s_mw - 130 - GAP, GAP, 130, 38, clear_track_cb, NULL);
	s_map_info = text(p, &lv_font_montserrat_14, COL_TEXT);
	backing(s_map_info);
	lv_obj_set_pos(s_map_info, GAP, s_mh - 28);
	s_credit = text(p, &lv_font_montserrat_12, COL_TEXT);
	backing(s_credit);
	lv_obj_align(s_credit, LV_ALIGN_BOTTOM_RIGHT, -GAP, -GAP);
	s_laid_z = -1;
	s_laid_track = (size_t)-1;
}

static void pause_cb(lv_event_t *e)
{
	(void)e;
	s_con_paused = !s_con_paused;
	if (s_con_pause)
		label_text(btn_label(s_con_pause), s_con_paused ? LV_SYMBOL_PLAY "  RESUME" : LV_SYMBOL_PAUSE "  PAUSE");
	s_con_shown = (uint32_t)-1;
	refresh(NULL);
}

static void con_clear_cb(lv_event_t *e)
{
	(void)e;
	s_con_base = s_g.log_count;
	s_con_shown = (uint32_t)-1;
	refresh(NULL);
}

static void build_console_small(lv_obj_t *p, int ph)
{
	s_con_pause = NULL;
	s_src_label = text(p, &lv_font_montserrat_10, COL_WHITE);
	lv_obj_set_pos(s_src_label, GAP, 2);
	lv_obj_set_size(s_src_label, s_w - 2 * GAP, 13);
	lv_label_set_long_mode(s_src_label, LV_LABEL_LONG_MODE_DOTS);
	s_con_stats = text(p, &lv_font_montserrat_10, COL_DIM);
	lv_obj_set_pos(s_con_stats, GAP, 15);
	lv_obj_set_size(s_con_stats, s_w - 2 * GAP, 24);
	lv_label_set_long_mode(s_con_stats, LV_LABEL_LONG_MODE_DOTS);
	int top = 41, bh = ph - top - GAP;
	lv_obj_t *bg = box(p, GAP, top, s_w - 2 * GAP, bh, 0x020607);
	lv_obj_set_style_radius(bg, 4, 0);
	s_con_text = text(bg, &lv_font_montserrat_10, COL_TEXT);
	lv_obj_set_pos(s_con_text, 4, 3);
	lv_obj_set_width(s_con_text, s_w - 2 * GAP - 8);
	lv_label_set_long_mode(s_con_text, LV_LABEL_LONG_MODE_CLIP);
	s_con_lines = (bh - 6) / lv_font_get_line_height(&lv_font_montserrat_10);
	if (s_con_lines < 1)
		s_con_lines = 1;
	s_con_shown = (uint32_t)-1;
}

static void build_console(void)
{
	lv_obj_t *p = new_page(4);
	int ph = s_h - TOP_H;
	if (s_small) {
		build_console_small(p, ph);
		return;
	}
	s_con_pause = button(p, s_con_paused ? LV_SYMBOL_PLAY "  RESUME" : LV_SYMBOL_PAUSE "  PAUSE", GAP, GAP, 120, 34, pause_cb, NULL);
	button(p, "CLEAR", GAP + 128, GAP, 90, 34, con_clear_cb, NULL);
	s_con_stats = text(p, &lv_font_montserrat_12, COL_DIM);
	lv_obj_set_pos(s_con_stats, GAP + 230, GAP);
	lv_obj_set_width(s_con_stats, s_w - GAP * 2 - 230);
	lv_label_set_long_mode(s_con_stats, LV_LABEL_LONG_MODE_WRAP);
	lv_obj_t *bg = box(p, GAP, GAP * 2 + 34, s_w - 2 * GAP, ph - 3 * GAP - 34, 0x020607);
	lv_obj_set_style_radius(bg, 6, 0);
	s_con_text = text(bg, &lv_font_montserrat_12, COL_TEXT);
	lv_obj_set_pos(s_con_text, 8, 6);
	lv_obj_set_width(s_con_text, s_w - 2 * GAP - 16);
	lv_label_set_long_mode(s_con_text, LV_LABEL_LONG_MODE_CLIP);
	s_con_lines = (ph - 3 * GAP - 34 - 12) / 15;
	if (s_con_lines < 1)
		s_con_lines = 1;
	if (s_con_lines > GNSS_LOG_LINES)
		s_con_lines = GNSS_LOG_LINES;
	s_con_shown = (uint32_t)-1;
}

static void card(int i, const char *val, const char *sub, uint32_t col)
{
	label_text(s_card_val[i], val);
	label_text(s_card_sub[i], sub);
	text_col(s_card_val[i], col);
}

static void update_fix(void)
{
	const gnss_fix_t *f = &s_g.fix;
	char v[96], s[160];
	bool ok = fix_ok();
	uint32_t live = ok ? COL_TEXT : COL_GREY;
	uint32_t bc;

	badge(v, sizeof(v), &bc);
	const char *q = quality_name(f->quality);
	if (q && f->pos_mode)
		snprintf(s, sizeof(s), "%s, mode %c", q, f->pos_mode);
	else if (f->pos_mode)
		snprintf(s, sizeof(s), "mode %c", f->pos_mode);
	else
		snprintf(s, sizeof(s), "%s", q ? q : "");
	if (s_small && !data_fresh() && s_src[0])
		snprintf(s, sizeof(s), "%.150s", s_src);
	card(0, v, s[0] ? s : "-", bc);

	if (f->have_pos) {
		char d[48];
		snprintf(v, sizeof(v), "%.7f\xc2\xb0", f->lat);
		dms(f->lat, 'N', 'S', d, sizeof(d));
		card(1, v, d, live);
		snprintf(v, sizeof(v), "%.7f\xc2\xb0", f->lon);
		dms(f->lon, 'E', 'W', d, sizeof(d));
		card(2, v, d, live);
	} else {
		card(1, "-", "waiting for a fix", COL_GREY);
		card(2, "-", "", COL_GREY);
	}
	if (f->have_alt) {
		snprintf(v, sizeof(v), "%.1f m", f->alt_m);
		if (f->have_geoid)
			snprintf(s, sizeof(s), "%.0f ft MSL, geoid %+.1f m", f->alt_m / 0.3048, f->geoid_m);
		else
			snprintf(s, sizeof(s), "%.0f ft MSL", f->alt_m / 0.3048);
		card(3, v, s, live);
	} else {
		card(3, "-", "", COL_GREY);
	}
	if (f->have_speed) {
		double kmh = f->speed_kn * 1.852;
		snprintf(v, sizeof(v), "%.1f km/h", kmh);
		if (f->have_climb)
			snprintf(s, sizeof(s), "%.1f mph, %.1f kn, climb %+.1f m/s", kmh / 1.609344, f->speed_kn, f->climb_ms);
		else
			snprintf(s, sizeof(s), "%.1f mph, %.1f kn", kmh / 1.609344, f->speed_kn);
		card(4, v, s, live);
	} else {
		card(4, "-", "", COL_GREY);
	}
	if (f->have_course) {
		snprintf(v, sizeof(v), "%.1f\xc2\xb0 %s", f->course, compass(f->course));
		card(5, v, f->have_speed && f->speed_kn < 1.0 ? "not moving: course is noise" : "true, over the ground", live);
	} else {
		card(5, "-", "", COL_GREY);
	}
	int used = 0, inview = 0, per[SYS_COUNT] = {0};
	for (int i = 0; i < s_g.nsats; i++) {
		if (s_g.sats[i].seen_ms && s_now - s_g.sats[i].seen_ms <= GNSS_SAT_KEEP_MS)
			inview++;
		if (gnss_sat_used(&s_g.sats[i], s_now)) {
			used++;
			per[s_g.sats[i].sys]++;
		}
	}
	if (f->sats_used > used)
		used = f->sats_used;
	snprintf(v, sizeof(v), "%d / %d", used, inview);
	int k = snprintf(s, sizeof(s), "used / in view");
	for (int sy = 0; sy < SYS_COUNT && k < (int)sizeof(s) - 16; sy++)
		if (per[sy])
			k += snprintf(s + k, sizeof(s) - (size_t)k, "  %c%d", gnss_sys_letter(sy), per[sy]);
	card(6, data_fresh() ? v : "-", s, data_fresh() ? COL_TEXT : COL_GREY);
	if (f->hdop > 0 || f->pdop > 0) {
		snprintf(v, sizeof(v), "HDOP %.2f", f->hdop);
		snprintf(s, sizeof(s), "PDOP %.2f   VDOP %.2f", f->pdop, f->vdop);
		card(7, v, s, f->hdop > 0 && f->hdop <= 2.0 ? live : COL_WARN);
	} else {
		card(7, "-", "", COL_GREY);
	}
	if (f->have_acc) {
		snprintf(v, sizeof(v), "+/-%.1f m", f->acc_h);
		snprintf(s, sizeof(s), "horizontal; vertical +/-%.1f m", f->acc_v);
		card(8, v, s, live);
	} else if (f->hdop > 0 && ok) {
		snprintf(v, sizeof(v), "~%.0f m", f->hdop * 2.5);
		card(8, v, "estimate (HDOP x 2.5 m)", live);
	} else {
		card(8, "-", "", COL_GREY);
	}
	if (f->have_time) {
		snprintf(v, sizeof(v), "%02d:%02d:%02d", f->hour, f->min, (int)f->sec);
		if (f->have_date)
			snprintf(s, sizeof(s), "%04d-%02d-%02d", f->year, f->month, f->day);
		else
			snprintf(s, sizeof(s), "no date yet");
		card(9, v, s, data_fresh() ? COL_TEXT : COL_GREY);
	} else {
		card(9, "-", "", COL_GREY);
	}
	if (s_clock_msg[0] && s_now - s_clock_msg_ms < 6000) {
		card(10, "-", s_clock_msg, COL_WARN);
		if (f->have_epoch) {
			snprintf(v, sizeof(v), "%+.2f s", f->clock_offset);
			label_text(s_card_val[10], v);
		}
	} else if (f->have_epoch && s_now - f->epoch_ms < STALE_MS && s_live) {
		snprintf(v, sizeof(v), "%+.2f s", f->clock_offset);
		card(10, v, "system clock vs GPS (about)", fabs(f->clock_offset) < 2.0 ? COL_TEXT : COL_WARN);
	} else {
		card(10, "-", s_live ? "waiting for the date" : "only with a live receiver", COL_GREY);
	}
	if (f->have_pos) {
		char g[7];
		gnss_maidenhead(f->lat, f->lon, g);
		card(11, g, "Maidenhead locator", live);
	} else {
		card(11, "-", "", COL_GREY);
	}
	const char *rx = s_g.antenna[0] ? s_g.antenna : s_g.text[0] ? s_g.text : "-";
	k = 0;
	s[0] = 0;
	for (int i = 0; i < s_g.ntypes && k < (int)sizeof(s) - 10; i++)
		k += snprintf(s + k, sizeof(s) - (size_t)k, "%s%s", i ? " " : "", s_g.types[i].name);
	bool ant_open = !ok && s_g.antenna[0] && strstr(s_g.antenna, "OPEN");
	bool ant_short = !ok && s_g.antenna[0] && strstr(s_g.antenna, "SHORT");
	const char *rx_sub = ant_open ? "check the antenna cable and plug" : ant_short ? "shorted: check the antenna cable" : s[0] ? s : "no sentences yet";
	card(12, rx, rx_sub, ant_open || ant_short ? COL_BAD : COL_TEXT);
	if (s_track_m >= 1000.0)
		snprintf(v, sizeof(v), "%.2f km", s_track_m / 1000.0);
	else
		snprintf(v, sizeof(v), "%.0f m", s_track_m);
	if (s_gpx) {
		int sec = (int)((s_now - s_rec_start) / 1000);
		snprintf(s, sizeof(s), "REC %02d:%02d:%02d, %u points", sec / 3600, sec / 60 % 60, sec % 60, s_rec_pts);
	} else {
		snprintf(s, sizeof(s), "%zu trail points, not recording", s_track_n);
	}
	card(13, v, s, COL_TEXT);
}

static void update_sky(void)
{
	static gnss_sat_t sats[GNSS_MAX_SATS];
	int n = s_g.nsats;
	memcpy(sats, s_g.sats, sizeof(gnss_sat_t) * (size_t)n);
	qsort(sats, (size_t)n, sizeof(gnss_sat_t), gnss_sat_cmp);
	int shown = 0, cnt[SYS_COUNT] = {0}, use[SYS_COUNT] = {0}, sum[SYS_COUNT] = {0}, sn[SYS_COUNT] = {0};
	for (int i = 0; i < n; i++) {
		gnss_sat_t *s = &sats[i];
		int snr = gnss_sat_snr(s, s_now);
		bool used = gnss_sat_used(s, s_now);
		if (s->seen_ms && s_now - s->seen_ms <= GNSS_SAT_KEEP_MS)
			cnt[s->sys]++;
		if (used)
			use[s->sys]++;
		if (snr) {
			sum[s->sys] += snr;
			sn[s->sys]++;
		}
		if (s->elev == GNSS_ELEV_NONE || s->elev < 0 || shown >= SKY_MAX)
			continue;
		double r = s_sky_r * (90.0 - s->elev) / 90.0;
		double a = s->azim * M_PI / 180.0;
		int x = s_sky_cx + (int)lround(r * sin(a)) - s_sky_dot / 2, y = s_sky_cy - (int)lround(r * cos(a)) - s_sky_dot / 2;
		skysat_t *d = &s_sky[shown++];
		uint32_t col = SYS_COL[s->sys];
		lv_obj_set_pos(d->dot, x, y);
		lv_obj_set_style_border_color(d->dot, lv_color_hex(col), 0);
		lv_obj_set_style_bg_color(d->dot, lv_color_hex(used ? col : COL_BG), 0);
		lv_obj_set_style_opa(d->dot, snr ? LV_OPA_COVER : LV_OPA_50, 0);
		char b[8];
		snprintf(b, sizeof(b), "%d", s->prn);
		label_text(d->label, b);
		text_col(d->label, used ? COL_BG : col);
		lv_obj_set_hidden(d->dot, false);
	}
	for (int i = shown; i < SKY_MAX; i++)
		lv_obj_set_hidden(s_sky[i].dot, true);
	int tu = 0, tv = 0;
	for (int s = 0; s < SYS_COUNT; s++) {
		char b[80];
		tu += use[s];
		tv += cnt[s];
		if ((cnt[s] || use[s]) && s_small) {
			if (sn[s])
				snprintf(b, sizeof(b), "%-8s %2d / %-2d   %d dB", gnss_sys_name(s), use[s], cnt[s], sum[s] / sn[s]);
			else
				snprintf(b, sizeof(b), "%-8s %2d / %-2d   -", gnss_sys_name(s), use[s], cnt[s]);
		} else if (cnt[s] || use[s]) {
			if (sn[s])
				snprintf(b, sizeof(b), "%-8s  %2d / %-2d   %d dB", gnss_sys_name(s), use[s], cnt[s], sum[s] / sn[s]);
			else
				snprintf(b, sizeof(b), "%-8s  %2d / %-2d   -", gnss_sys_name(s), use[s], cnt[s]);
		} else {
			snprintf(b, sizeof(b), "%-8s  -", gnss_sys_name(s));
		}
		label_text(s_legend_txt[s], b);
		lv_obj_set_style_opa(s_legend_txt[s], cnt[s] || use[s] ? LV_OPA_COVER : LV_OPA_40, 0);
		lv_obj_set_style_opa(s_legend_dot[s], cnt[s] || use[s] ? LV_OPA_COVER : LV_OPA_40, 0);
	}
	char b[200];
	if (s_small)
		snprintf(b, sizeof(b), "%d used, %d in view, %d plotted", tu, tv, shown);
	else
		snprintf(b, sizeof(b), "%d used, %d in view, %d plotted.\nFilled = used in the fix, ring = in view, faded = no signal.", tu,
			tv, shown);
	label_text(s_sky_sum, b);
}

static void update_signal(void)
{
	static gnss_sat_t sats[GNSS_MAX_SATS];
	int n = 0;
	for (int i = 0; i < s_g.nsats; i++)
		if (s_g.sats[i].seen_ms && s_now - s_g.sats[i].seen_ms <= GNSS_SAT_KEEP_MS)
			sats[n++] = s_g.sats[i];
	qsort(sats, (size_t)n, sizeof(gnss_sat_t), gnss_sat_cmp);
	int fit = s_sig_w / 16;
	if (fit > BAR_MAX)
		fit = BAR_MAX;
	if (n > fit) {
		int j = 0;
		for (int i = 0; i < n; i++)
			if (gnss_sat_snr(&sats[i], s_now) > 0)
				sats[j++] = sats[i];
		n = j > fit ? fit : j;
	}
	int slot = n ? s_sig_w / n : s_sig_w;
	if (slot > 64)
		slot = 64;
	int bw = slot * 7 / 10;
	if (bw < 6)
		bw = 6;
	int used_n = 0;
	for (int i = 0; i < n; i++) {
		gnss_sat_t *s = &sats[i];
		sigbar_t *b = &s_bars[i];
		int snr = gnss_sat_snr(s, s_now);
		bool used = gnss_sat_used(s, s_now);
		used_n += used;
		int h = s_sig_h * (snr > 60 ? 60 : snr) / 60;
		if (h < 2)
			h = 2;
		int x = s_sig_x0 + i * slot + (slot - bw) / 2;
		uint32_t col = SYS_COL[s->sys];
		lv_obj_set_pos(b->bar, x, s_sig_y0 + s_sig_h - h);
		lv_obj_set_size(b->bar, bw, h);
		lv_obj_set_style_bg_color(b->bar, lv_color_hex(col), 0);
		lv_obj_set_style_bg_opa(b->bar, used ? LV_OPA_COVER : LV_OPA_40, 0);
		lv_obj_set_hidden(b->bar, false);
		char t[12];
		if (slot >= 20 && snr) {
			snprintf(t, sizeof(t), "%d", snr);
			label_text(b->val, t);
			lv_obj_set_pos(b->val, x + bw / 2 - (s_small ? 6 : 8), s_sig_y0 + s_sig_h - h - (s_small ? 12 : 16));
			lv_obj_set_hidden(b->val, false);
		} else {
			lv_obj_set_hidden(b->val, true);
		}
		if (slot >= 30)
			snprintf(t, sizeof(t), "%c%d", gnss_sys_letter(s->sys), s->prn);
		else
			snprintf(t, sizeof(t), "%d", s->prn);
		label_text(b->name, t);
		text_col(b->name, col);
		lv_obj_set_pos(b->name, x + bw / 2 - (slot >= 30 ? 12 : 7), s_sig_y0 + s_sig_h + (s_small ? 2 : 6));
		lv_obj_set_hidden(b->name, slot < 14);
	}
	for (int i = n; i < BAR_MAX; i++) {
		lv_obj_set_hidden(s_bars[i].bar, true);
		lv_obj_set_hidden(s_bars[i].val, true);
		lv_obj_set_hidden(s_bars[i].name, true);
	}
	char t[160];
	if (n)
		snprintf(t, sizeof(t), s_small ? "C/N0 dB-Hz, %d satellites, %d used (bright)" : "C/N0 in dB-Hz, %d satellites, %d used in the fix (bright bars)",
			n, used_n);
	else
		snprintf(t, sizeof(t), "C/N0 in dB-Hz: no satellites yet");
	label_text(s_sig_note, t);
}

static void update_map(void)
{
	const gnss_fix_t *f = &s_g.fix;
	bool ok = fix_ok();
	if (f->have_pos && s_zoom_auto) {
		s_mz = ZOOM_FIX;
		s_zoom_auto = false;
	}
	if (s_follow && f->have_pos) {
		s_mlat = f->lat;
		s_mlon = f->lon;
	}
	world_px(s_mlat, s_mlon, s_mz, &s_cwx, &s_cwy);
	unsigned landed = s_cfg.tile_landed ? s_cfg.tile_landed() : 0;
	bool moved = s_laid_z != s_mz || fabs(s_laid_lat - s_mlat) > 1e-7 || fabs(s_laid_lon - s_mlon) > 1e-7;
	if (moved || landed != s_laid_tiles) {
		layout_tiles();
		s_laid_z = s_mz;
		s_laid_lat = s_mlat;
		s_laid_lon = s_mlon;
		s_laid_tiles = landed;
	}
	if (moved || s_laid_track != s_track_n) {
		layout_trail();
		s_laid_track = s_track_n;
	}
	if (f->have_pos) {
		double x, y;
		local_px(f->lat, f->lon, &x, &y);
		lv_obj_set_pos(s_dot, (int32_t)lround(x) - s_dot_r, (int32_t)lround(y) - s_dot_r);
		lv_obj_set_style_bg_color(s_dot, lv_color_hex(ok ? COL_SEL : COL_GREY), 0);
		lv_obj_set_hidden(s_dot, false);
		double mpp = 156543.03392 * cos(f->lat * M_PI / 180.0) / pow(2.0, s_mz);
		int r = f->have_acc ? (int)lround(f->acc_h / mpp) : 0;
		if (ok && r >= 12 && r < 4000) {
			lv_obj_set_size(s_acc, 2 * r, 2 * r);
			lv_obj_set_pos(s_acc, (int32_t)lround(x) - r, (int32_t)lround(y) - r);
			lv_obj_set_hidden(s_acc, false);
		} else {
			lv_obj_set_hidden(s_acc, true);
		}
		if (ok && f->have_course && f->have_speed && f->speed_kn >= 1.5) {
			double a = f->course * M_PI / 180.0;
			s_head_pts[0].x = (lv_value_precise_t)x;
			s_head_pts[0].y = (lv_value_precise_t)y;
			s_head_pts[1].x = (lv_value_precise_t)(x + s_head_len * sin(a));
			s_head_pts[1].y = (lv_value_precise_t)(y - s_head_len * cos(a));
			lv_line_set_points(s_head, s_head_pts, 2);
			lv_obj_set_hidden(s_head, false);
		} else {
			lv_obj_set_hidden(s_head, true);
		}
	} else {
		lv_obj_set_hidden(s_dot, true);
		lv_obj_set_hidden(s_acc, true);
		lv_obj_set_hidden(s_head, true);
	}
	char b[200];
	const char *state = !f->have_pos ? "waiting for a fix" : ok ? (s_follow ? "following" : "panned") : "last known position";
	snprintf(b, sizeof(b), s_small ? "%.5f, %.5f  z%d  %s%s%s" : "%.5f, %.5f   z%d   %s%s%s", s_mlat, s_mlon, s_mz, state,
		s_map_note[0] ? (s_small ? "  " : "   ") : "", s_map_note);
	label_text(s_map_info, b);
}

static void update_console(void)
{
	if (s_now - s_rate_ms >= 1000) {
		int k = 0;
		double secs = s_rate_ms ? (s_now - s_rate_ms) / 1000.0 : 1.0;
		s_rate_text[0] = 0;
		for (int i = 0; i < s_g.ntypes; i++) {
			uint32_t prev = 0;
			for (int j = 0; j < s_rate_nprev; j++)
				if (!strcmp(s_rate_prev[j].name, s_g.types[i].name))
					prev = s_rate_prev[j].count;
			double r = s_rate_ms ? (s_g.types[i].count - prev) / secs : 0;
			if (k < (int)sizeof(s_rate_text) - 24)
				k += snprintf(s_rate_text + k, sizeof(s_rate_text) - (size_t)k, "%s%s %.0f/s", k ? "   " : "", s_g.types[i].name, r);
		}
		if (k < (int)sizeof(s_rate_text) - 60)
			snprintf(s_rate_text + k, sizeof(s_rate_text) - (size_t)k, "%s%u messages, %u bad checksums, %llu bytes", k ? "\n" : "",
				s_g.stats.sentences + s_g.stats.ubx, s_g.stats.bad, (unsigned long long)s_g.stats.bytes);
		memcpy(s_rate_prev, s_g.types, sizeof(s_rate_prev));
		s_rate_nprev = s_g.ntypes;
		s_rate_ms = s_now;
		if (!s_small)
			label_text(s_con_stats, s_rate_text);
	}
	if (s_small) {
		static char st[sizeof(s_rate_text) + 16];
		snprintf(st, sizeof(st), "%s%s", s_con_paused ? "PAUSED (space)   " : "", s_rate_text);
		label_text(s_con_stats, st);
	}
	if (s_con_paused || s_g.log_count == s_con_shown)
		return;
	s_con_shown = s_g.log_count;
	static char buf[GNSS_LOG_LINES * (GNSS_LOG_LEN + 1) + 1];
	uint32_t from = s_g.log_count > (uint32_t)s_con_lines ? s_g.log_count - (uint32_t)s_con_lines : 0;
	if (from < s_con_base)
		from = s_con_base;
	size_t k = 0;
	for (uint32_t i = from; i < s_g.log_count; i++) {
		const char *l = s_g.log[i % GNSS_LOG_LINES];
		size_t n = strlen(l);
		memcpy(buf + k, l, n);
		k += n;
		buf[k++] = '\n';
	}
	if (k)
		k--;
	buf[k] = 0;
	lv_label_set_text(s_con_text, k ? buf : "(nothing yet)");
}

static void update_bar(void)
{
	char b[260];
	uint32_t col;
	badge(b, sizeof(b), &col);
	label_text(s_badge, b);
	text_col(s_badge, col);
	uint32_t msgs = s_g.stats.sentences + s_g.stats.ubx;
	static int64_t last;
	if (s_now - last >= 1000) {
		s_msg_rate = last ? (int)((msgs - s_msgs_prev) * 1000 / (uint32_t)(s_now - last)) : 0;
		s_msgs_prev = msgs;
		last = s_now;
	}
	if (data_fresh())
		snprintf(b, sizeof(b), "%s, %d msg/s", s_src, s_msg_rate);
	else
		snprintf(b, sizeof(b), "%s", s_src);
	label_text(s_src_label, b);
	if (s_gpx) {
		int sec = (int)((s_now - s_rec_start) / 1000);
		snprintf(b, sizeof(b), LV_SYMBOL_STOP " %d:%02d", sec / 60, sec % 60);
		label_text(s_rec_label, b);
		text_col(s_rec_label, COL_BAD);
	} else {
		label_text(s_rec_label, s_small ? LV_SYMBOL_PLAY " REC" : LV_SYMBOL_PLAY "  REC");
		text_col(s_rec_label, COL_TEXT);
	}
}

static void refresh(lv_timer_t *t)
{
	(void)t;
	if (!s_snapshot || !s_badge)
		return;
	s_now = mono_ms();
	s_snapshot(&s_g, s_src, sizeof(s_src), &s_live);
	if (s_cfg.clock_result && s_cfg.clock_result(s_clock_msg, sizeof(s_clock_msg)))
		s_clock_msg_ms = s_now;
	track_update();
	rec_log();
	update_bar();
	switch (s_tab) {
	case 0:
		update_fix();
		break;
	case 1:
		update_sky();
		break;
	case 2:
		update_signal();
		break;
	case 3:
		update_map();
		break;
	default:
		update_console();
		break;
	}
}

static void layout(void)
{
	lv_display_t *d = lv_display_get_default();
	s_w = lv_display_get_horizontal_resolution(d);
	s_h = lv_display_get_vertical_resolution(d);
	s_small = s_h < 240 || s_w < 400;
	s_top = s_small ? TOP_SMALL : TOP_BIG;
	s_gap = s_small ? GAP_SMALL : GAP_BIG;
	lv_obj_clean(s_main);
	lv_obj_set_style_bg_color(s_main, lv_color_hex(COL_BG), 0);
	lv_obj_set_style_bg_opa(s_main, LV_OPA_COVER, 0);
	lv_obj_set_scrollable(s_main, false);
	build_bar();
	build_fix();
	build_sky();
	build_signal();
	build_map();
	build_console();
	s_rate_ms = 0;
	refresh(NULL);
}

static void relayout(void *arg)
{
	(void)arg;
	if (s_about) {
		lv_screen_load(s_main);
		lv_obj_delete(s_about);
		s_about = NULL;
	}
	layout();
}

static void on_resize(lv_event_t *e)
{
	(void)e;
	lv_async_call(relayout, NULL);
}

static void fix_scroll(int dy)
{
	if (s_page[0] && s_fix_step)
		lv_obj_scroll_by_bounded(s_page[0], 0, dy, LV_ANIM_ON);
}

static void map_key(int key)
{
	double step_x = s_mw / 3.0, step_y = s_mh / 3.0;
	switch (key) {
	case UI_KEY_UP:
		view_shift(0, -step_y);
		break;
	case UI_KEY_DOWN:
		view_shift(0, step_y);
		break;
	case UI_KEY_LEFT:
		view_shift(-step_x, 0);
		break;
	case UI_KEY_RIGHT:
		view_shift(step_x, 0);
		break;
	case UI_KEY_ZOOM_IN:
	case UI_KEY_PGUP:
		zoom_by(1);
		break;
	case UI_KEY_ZOOM_OUT:
	case UI_KEY_PGDN:
		zoom_by(-1);
		break;
	case UI_KEY_ENTER:
		recentre_cb(NULL);
		break;
	case 'c':
		clear_track_cb(NULL);
		break;
	default:
		break;
	}
}

void ui_key(int key)
{
	if (!s_main || !s_badge)
		return;
	if (s_about) {
		if (key == 'q' && s_cfg.quit)
			s_cfg.quit();
		else
			about_close_cb(NULL);
		return;
	}
	if (lv_screen_active() != s_main || s_drag_on)
		return;
	if (key >= '1' && key < '1' + TABS) {
		set_tab(key - '1');
		return;
	}
	switch (key) {
	case UI_KEY_TAB:
		set_tab((s_tab + 1) % TABS);
		return;
	case UI_KEY_BACKTAB:
		set_tab((s_tab + TABS - 1) % TABS);
		return;
	case 'q':
	case UI_KEY_ESC:
		if (s_cfg.quit)
			s_cfg.quit();
		return;
	case 'a':
		about_cb(NULL);
		return;
	case 'r':
		rec_cb(NULL);
		return;
	default:
		break;
	}
	if (s_tab == 3) {
		map_key(key);
		return;
	}
	if (key == UI_KEY_LEFT) {
		set_tab((s_tab + TABS - 1) % TABS);
		return;
	}
	if (key == UI_KEY_RIGHT) {
		set_tab((s_tab + 1) % TABS);
		return;
	}
	if (s_tab == 0) {
		if (key == UI_KEY_DOWN)
			fix_scroll(-s_fix_step);
		else if (key == UI_KEY_UP)
			fix_scroll(s_fix_step);
		else if (key == UI_KEY_PGDN)
			fix_scroll(-3 * s_fix_step);
		else if (key == UI_KEY_PGUP)
			fix_scroll(3 * s_fix_step);
		else if (key == 'c')
			clear_track_cb(NULL);
	} else if (s_tab == 4) {
		if (key == ' ')
			pause_cb(NULL);
		else if (key == 'c')
			con_clear_cb(NULL);
	}
}

void ui_start(const ui_config_t *cfg, ui_snapshot_fn snapshot)
{
	s_cfg = *cfg;
	s_snapshot = snapshot;
	s_track = malloc(sizeof(pt_t) * TRACK_MAX);
	s_main = lv_screen_active();
	find_style();
	layout();
	lv_display_add_event_cb(lv_display_get_default(), on_resize, LV_EVENT_RESOLUTION_CHANGED, NULL);
	lv_timer_create(refresh, 250, NULL);
}

void ui_stop(void)
{
	rec_stop();
}
