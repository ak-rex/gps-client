#define _GNU_SOURCE
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "gnss.h"

#define MAX_FIELDS 48

static const char *const SYS_NAMES[SYS_COUNT] = {"GPS", "GLONASS", "Galileo", "BeiDou", "QZSS", "NavIC", "SBAS"};
static const char SYS_LETTERS[SYS_COUNT] = {'G', 'R', 'E', 'C', 'J', 'I', 'S'};

const char *gnss_sys_name(int sys)
{
	return sys >= 0 && sys < SYS_COUNT ? SYS_NAMES[sys] : "?";
}

char gnss_sys_letter(int sys)
{
	return sys >= 0 && sys < SYS_COUNT ? SYS_LETTERS[sys] : '?';
}

static double sys_realtime(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_REALTIME, &ts);
	return (double)ts.tv_sec + ts.tv_nsec / 1e9;
}

void gnss_init(gnss_t *g)
{
	memset(g, 0, sizeof(*g));
	g->fix.quality = -1;
	g->realtime = sys_realtime;
}

static void log_line(gnss_t *g, const char *s)
{
	char *dst = g->log[g->log_count % GNSS_LOG_LINES];
	snprintf(dst, GNSS_LOG_LEN, "%s", s);
	g->log_count++;
}

static void count_type(gnss_t *g, const char *name)
{
	for (int i = 0; i < g->ntypes; i++) {
		if (strcmp(g->types[i].name, name) == 0) {
			g->types[i].count++;
			return;
		}
	}
	if (g->ntypes < GNSS_TYPES) {
		snprintf(g->types[g->ntypes].name, sizeof(g->types[0].name), "%s", name);
		g->types[g->ntypes].count = 1;
		g->ntypes++;
	}
}

static int hexval(char c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'A' && c <= 'F')
		return c - 'A' + 10;
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	return -1;
}

static int split(char *s, char **f, int max)
{
	int n = 0;
	f[n++] = s;
	for (char *p = s; *p && n < max; p++) {
		if (*p == ',') {
			*p = 0;
			f[n++] = p + 1;
		}
	}
	return n;
}

static bool num(const char *s, double *v)
{
	if (!s || !*s)
		return false;
	char *end;
	double d = strtod(s, &end);
	if (end == s)
		return false;
	*v = d;
	return true;
}

static bool inum(const char *s, int *v)
{
	double d;
	if (!num(s, &d))
		return false;
	*v = (int)d;
	return true;
}

static bool coord(const char *v, const char *hemi, double *out)
{
	double d;
	if (!num(v, &d) || !hemi || !*hemi)
		return false;
	double deg = floor(d / 100.0);
	double val = deg + (d - deg * 100.0) / 60.0;
	if (*hemi == 'S' || *hemi == 'W')
		val = -val;
	*out = val;
	return true;
}

static bool hms(gnss_t *g, const char *s)
{
	double t;
	if (!num(s, &t) || strlen(s) < 6)
		return false;
	int hh = (int)(t / 10000.0);
	int mm = (int)(t / 100.0) % 100;
	double ss = t - hh * 10000.0 - mm * 100.0;
	if (hh > 23 || mm > 59 || ss >= 61.0)
		return false;
	g->fix.have_time = true;
	g->fix.hour = hh;
	g->fix.min = mm;
	g->fix.sec = ss;
	return true;
}

static void set_epoch(gnss_t *g, int64_t now_ms)
{
	if (!g->fix.have_time || !g->fix.have_date)
		return;
	struct tm tm = {0};
	tm.tm_year = g->fix.year - 1900;
	tm.tm_mon = g->fix.month - 1;
	tm.tm_mday = g->fix.day;
	tm.tm_hour = g->fix.hour;
	tm.tm_min = g->fix.min;
	tm.tm_sec = (int)g->fix.sec;
	time_t t = timegm(&tm);
	if (t == (time_t)-1)
		return;
	g->fix.epoch = (double)t + (g->fix.sec - (int)g->fix.sec);
	g->fix.epoch_ms = now_ms;
	g->fix.have_epoch = true;
	g->fix.clock_offset = (g->realtime ? g->realtime() : sys_realtime()) - g->fix.epoch;
}

static void position(gnss_t *g, double lat, double lon, int64_t now_ms)
{
	if (fabs(lat) > 90.0 || fabs(lon) > 180.0)
		return;
	g->fix.have_pos = true;
	g->fix.lat = lat;
	g->fix.lon = lon;
	g->fix.fix_ms = now_ms;
	g->pending_pos = true;
	g->pending_ms = now_ms;
}

static void epoch_done(gnss_t *g)
{
	if (g->pending_pos) {
		g->fix.gen++;
		g->pending_pos = false;
	}
}

static int norm_prn(int sys, int prn)
{
	switch (sys) {
	case SYS_SBAS:
		return prn >= 33 && prn <= 64 ? prn + 87 : prn;
	case SYS_GLONASS:
		return prn >= 65 && prn <= 99 ? prn - 64 : prn;
	case SYS_GALILEO:
		return prn > 300 ? prn - 300 : prn;
	case SYS_BEIDOU:
		if (prn > 400)
			return prn - 400;
		if (prn > 200)
			return prn - 200;
		return prn >= 160 && prn <= 163 ? prn - 100 : prn;
	case SYS_QZSS:
		return prn >= 193 ? prn - 192 : prn;
	default:
		return prn;
	}
}

static int sys_by_prn(int prn)
{
	if (prn >= 1 && prn <= 32)
		return SYS_GPS;
	if (prn >= 33 && prn <= 64)
		return SYS_SBAS;
	if (prn >= 65 && prn <= 99)
		return SYS_GLONASS;
	if (prn >= 120 && prn <= 158)
		return SYS_SBAS;
	if (prn >= 193 && prn <= 202)
		return SYS_QZSS;
	if (prn >= 201 && prn <= 263)
		return SYS_BEIDOU;
	if (prn >= 301 && prn <= 336)
		return SYS_GALILEO;
	if (prn >= 401 && prn <= 463)
		return SYS_BEIDOU;
	return -1;
}

static int sys_by_id(int id)
{
	switch (id) {
	case 1:
		return SYS_GPS;
	case 2:
		return SYS_GLONASS;
	case 3:
		return SYS_GALILEO;
	case 4:
		return SYS_BEIDOU;
	case 5:
		return SYS_QZSS;
	case 6:
		return SYS_NAVIC;
	default:
		return -1;
	}
}

static int sys_by_talker(const char *t)
{
	if (!strncmp(t, "GP", 2))
		return SYS_GPS;
	if (!strncmp(t, "GL", 2))
		return SYS_GLONASS;
	if (!strncmp(t, "GA", 2))
		return SYS_GALILEO;
	if (!strncmp(t, "GB", 2) || !strncmp(t, "BD", 2))
		return SYS_BEIDOU;
	if (!strncmp(t, "GQ", 2) || !strncmp(t, "QZ", 2))
		return SYS_QZSS;
	if (!strncmp(t, "GI", 2))
		return SYS_NAVIC;
	return -1;
}

static bool resolve(int talker_sys, int prn, int *sys, int *out)
{
	int s = talker_sys;
	if (s == SYS_GPS || s < 0) {
		int byp = sys_by_prn(prn);
		if (s < 0 || (byp >= 0 && byp != SYS_GPS))
			s = byp;
	}
	if (s < 0 || prn <= 0)
		return false;
	*sys = s;
	*out = norm_prn(s, prn);
	return true;
}

static gnss_sat_t *sat_get(gnss_t *g, int sys, int prn)
{
	for (int i = 0; i < g->nsats; i++)
		if (g->sats[i].sys == sys && g->sats[i].prn == prn)
			return &g->sats[i];
	if (g->nsats >= GNSS_MAX_SATS)
		return NULL;
	gnss_sat_t *s = &g->sats[g->nsats++];
	memset(s, 0, sizeof(*s));
	s->sys = (uint8_t)sys;
	s->prn = (uint16_t)prn;
	s->elev = GNSS_ELEV_NONE;
	return s;
}

static int sig_slot(int sig)
{
	return sig <= 1 ? 0 : 1 + (sig - 2) % (GNSS_SIGS - 1);
}

static void do_gga(gnss_t *g, char **f, int n, int64_t now)
{
	double lat, lon, v;
	int q = 0;
	if (n < 10)
		return;
	hms(g, f[1]);
	if (inum(f[6], &q))
		g->fix.quality = q;
	if (q > 0 && coord(f[2], f[3], &lat) && coord(f[4], f[5], &lon))
		position(g, lat, lon, now);
	if (inum(f[7], &q))
		g->fix.sats_used = q;
	if (num(f[8], &v))
		g->fix.hdop = v;
	if (num(f[9], &v)) {
		g->fix.alt_m = v;
		g->fix.have_alt = true;
	}
	if (n > 11 && num(f[11], &v)) {
		g->fix.geoid_m = v;
		g->fix.have_geoid = true;
	}
	g->fix.from_ubx = false;
	epoch_done(g);
}

static void do_gns(gnss_t *g, char **f, int n, int64_t now)
{
	double lat, lon, v;
	int q;
	if (n < 10)
		return;
	hms(g, f[1]);
	bool any = false;
	for (const char *m = f[6]; *m; m++)
		if (*m != 'N')
			any = true;
	if (any && coord(f[2], f[3], &lat) && coord(f[4], f[5], &lon))
		position(g, lat, lon, now);
	if (f[6][0])
		g->fix.pos_mode = f[6][0];
	if (inum(f[7], &q))
		g->fix.sats_used = q;
	if (num(f[8], &v))
		g->fix.hdop = v;
	if (num(f[9], &v)) {
		g->fix.alt_m = v;
		g->fix.have_alt = true;
	}
	if (num(f[10], &v)) {
		g->fix.geoid_m = v;
		g->fix.have_geoid = true;
	}
	epoch_done(g);
}

static void do_rmc(gnss_t *g, char **f, int n, int64_t now)
{
	double lat, lon, v;
	if (n < 10)
		return;
	hms(g, f[1]);
	g->fix.status = f[2][0];
	if (f[2][0] == 'A' && coord(f[3], f[4], &lat) && coord(f[5], f[6], &lon))
		position(g, lat, lon, now);
	if (num(f[7], &v)) {
		g->fix.speed_kn = v;
		g->fix.have_speed = true;
	}
	if (num(f[8], &v)) {
		g->fix.course = v;
		g->fix.have_course = true;
	} else if (f[2][0] == 'A') {
		g->fix.have_course = false;
	}
	if (strlen(f[9]) == 6) {
		int d = atoi(f[9]);
		int yy = d % 100;
		g->fix.day = d / 10000;
		g->fix.month = (d / 100) % 100;
		g->fix.year = yy < 80 ? 2000 + yy : 1900 + yy;
		g->fix.have_date = g->fix.day >= 1 && g->fix.month >= 1 && g->fix.month <= 12;
	}
	if (n > 12 && f[12][0])
		g->fix.pos_mode = f[12][0];
	set_epoch(g, now);
	epoch_done(g);
}

static void do_gll(gnss_t *g, char **f, int n, int64_t now)
{
	double lat, lon;
	if (n < 7)
		return;
	hms(g, f[5]);
	if (f[6][0] == 'A' && coord(f[1], f[2], &lat) && coord(f[3], f[4], &lon))
		position(g, lat, lon, now);
	epoch_done(g);
}

static void do_vtg(gnss_t *g, char **f, int n)
{
	double v;
	if (n < 8)
		return;
	if (num(f[1], &v)) {
		g->fix.course = v;
		g->fix.have_course = true;
	}
	if (num(f[5], &v)) {
		g->fix.speed_kn = v;
		g->fix.have_speed = true;
	} else if (num(f[7], &v)) {
		g->fix.speed_kn = v / 1.852;
		g->fix.have_speed = true;
	}
}

static void do_gsa(gnss_t *g, const char *talker, char **f, int n, int64_t now)
{
	double v;
	int mode;
	if (n < 18)
		return;
	if (inum(f[2], &mode))
		g->fix.mode = mode;
	if (num(f[15], &v))
		g->fix.pdop = v;
	if (num(f[16], &v))
		g->fix.hdop = v;
	if (num(f[17], &v))
		g->fix.vdop = v;
	int tsys = sys_by_talker(talker);
	int id;
	if (n > 18 && inum(f[18], &id) && sys_by_id(id) >= 0)
		tsys = sys_by_id(id);
	for (int i = 3; i < 15; i++) {
		int prn, sys, p;
		if (!inum(f[i], &prn) || !resolve(tsys, prn, &sys, &p))
			continue;
		gnss_sat_t *s = sat_get(g, sys, p);
		if (s)
			s->used_ms = now;
	}
}

static void do_gsv(gnss_t *g, const char *talker, char **f, int n, int64_t now)
{
	if (n < 4)
		return;
	int tsys = sys_by_talker(talker);
	int groups = (n - 4) / 4;
	int sig = 1;
	if ((n - 4) % 4 == 1) {
		int sv = hexval(f[n - 1][0]);
		if (sv >= 0)
			sig = sv;
	}
	for (int k = 0; k < groups; k++) {
		char **q = f + 4 + k * 4;
		int prn, sys, p, el, az, snr;
		if (!inum(q[0], &prn) || !resolve(tsys, prn, &sys, &p))
			continue;
		gnss_sat_t *s = sat_get(g, sys, p);
		if (!s)
			continue;
		s->seen_ms = now;
		if (inum(q[1], &el) && el >= -90 && el <= 90)
			s->elev = (int16_t)el;
		if (inum(q[2], &az) && az >= 0 && az <= 360)
			s->azim = (int16_t)az;
		int slot = sig_slot(sig);
		if (inum(q[3], &snr) && snr >= 0 && snr < 100) {
			s->snr[slot] = (uint8_t)snr;
			s->snr_ms[slot] = now;
		} else {
			s->snr[slot] = 0;
			s->snr_ms[slot] = now;
		}
	}
}

static void do_zda(gnss_t *g, char **f, int n, int64_t now)
{
	int d, m, y;
	if (n < 5)
		return;
	if (!hms(g, f[1]))
		return;
	if (inum(f[2], &d) && inum(f[3], &m) && inum(f[4], &y) && d >= 1 && m >= 1 && m <= 12 && y > 1980) {
		g->fix.day = d;
		g->fix.month = m;
		g->fix.year = y;
		g->fix.have_date = true;
		set_epoch(g, now);
	}
}

static void do_gst(gnss_t *g, char **f, int n)
{
	double la, lo, al;
	if (n < 9)
		return;
	if (num(f[6], &la) && num(f[7], &lo)) {
		g->fix.acc_h = sqrt(la * la + lo * lo);
		g->fix.have_acc = true;
		g->fix.acc_v = num(f[8], &al) ? al : 0.0;
	}
}

static void do_txt(gnss_t *g, char **f, int n)
{
	if (n < 5)
		return;
	snprintf(g->text, sizeof(g->text), "%s", f[4]);
	if (strstr(f[4], "ANTENNA") || strstr(f[4], "antenna"))
		snprintf(g->antenna, sizeof(g->antenna), "%s", f[4]);
}

bool gnss_line(gnss_t *g, const char *line, int64_t now_ms)
{
	char buf[GNSS_LOG_LEN];
	size_t len = strlen(line);
	while (len && (line[len - 1] == '\r' || line[len - 1] == '\n' || line[len - 1] == ' '))
		len--;
	if (len < 9 || len >= sizeof(buf) || (line[0] != '$' && line[0] != '!'))
		return false;
	memcpy(buf, line, len);
	buf[len] = 0;
	char *star = strrchr(buf, '*');
	if (!star || star - buf < 6 || strlen(star) != 3) {
		g->stats.bad++;
		return false;
	}
	int hi = hexval(star[1]), lo = hexval(star[2]);
	uint8_t want = 0;
	for (char *p = buf + 1; p < star; p++)
		want ^= (uint8_t)*p;
	if (hi < 0 || lo < 0 || want != (uint8_t)(hi * 16 + lo)) {
		g->stats.bad++;
		return false;
	}
	log_line(g, buf);
	*star = 0;
	g->stats.sentences++;
	g->stats.last_ms = now_ms;

	char *f[MAX_FIELDS];
	int n = split(buf + 1, f, MAX_FIELDS);
	const char *addr = f[0];
	char talker[3] = {0};
	const char *type;
	if (addr[0] == 'P') {
		count_type(g, addr);
		return true;
	}
	if (strlen(addr) < 5)
		return true;
	talker[0] = addr[0];
	talker[1] = addr[1];
	type = addr + 2;
	count_type(g, type);
	if (!strcmp(type, "GGA"))
		do_gga(g, f, n, now_ms);
	else if (!strcmp(type, "RMC"))
		do_rmc(g, f, n, now_ms);
	else if (!strcmp(type, "GNS"))
		do_gns(g, f, n, now_ms);
	else if (!strcmp(type, "GLL"))
		do_gll(g, f, n, now_ms);
	else if (!strcmp(type, "VTG"))
		do_vtg(g, f, n);
	else if (!strcmp(type, "GSA"))
		do_gsa(g, talker, f, n, now_ms);
	else if (!strcmp(type, "GSV"))
		do_gsv(g, talker, f, n, now_ms);
	else if (!strcmp(type, "ZDA"))
		do_zda(g, f, n, now_ms);
	else if (!strcmp(type, "GST"))
		do_gst(g, f, n);
	else if (!strcmp(type, "TXT"))
		do_txt(g, f, n);
	return true;
}

static uint16_t u2(const uint8_t *p)
{
	return (uint16_t)(p[0] | p[1] << 8);
}

static uint32_t u4(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static int32_t i4(const uint8_t *p)
{
	return (int32_t)u4(p);
}

static int ubx_sys(int id)
{
	switch (id) {
	case 0:
		return SYS_GPS;
	case 1:
		return SYS_SBAS;
	case 2:
		return SYS_GALILEO;
	case 3:
		return SYS_BEIDOU;
	case 5:
		return SYS_QZSS;
	case 6:
		return SYS_GLONASS;
	case 7:
		return SYS_NAVIC;
	default:
		return -1;
	}
}

static void ubx_pvt(gnss_t *g, const uint8_t *p, int len, int64_t now)
{
	if (len < 92)
		return;
	uint8_t valid = p[11];
	int fix_type = p[20];
	uint8_t flags = p[21];
	if (valid & 0x02) {
		g->fix.have_time = true;
		g->fix.hour = p[8];
		g->fix.min = p[9];
		double ns = i4(p + 16) / 1e9;
		g->fix.sec = p[10] + (ns > 0 ? ns : 0);
	}
	if (valid & 0x01) {
		g->fix.year = u2(p + 4);
		g->fix.month = p[6];
		g->fix.day = p[7];
		g->fix.have_date = true;
	}
	if ((valid & 0x03) == 0x03)
		set_epoch(g, now);
	g->fix.mode = fix_type == 2 ? 2 : (fix_type == 3 || fix_type == 4) ? 3 : 1;
	int carr = flags >> 6;
	if (!(flags & 0x01))
		g->fix.quality = fix_type == 1 ? 6 : 0;
	else
		g->fix.quality = carr == 2 ? 4 : carr == 1 ? 5 : (flags & 0x02) ? 2 : 1;
	g->fix.status = (flags & 0x01) ? 'A' : 'V';
	g->fix.sats_used = p[23];
	if ((flags & 0x01) && fix_type >= 2) {
		position(g, i4(p + 28) / 1e7, i4(p + 24) / 1e7, now);
		g->fix.alt_m = i4(p + 36) / 1000.0;
		g->fix.have_alt = fix_type != 2;
		g->fix.geoid_m = (i4(p + 32) - i4(p + 36)) / 1000.0;
		g->fix.have_geoid = true;
		g->fix.acc_h = u4(p + 40) / 1000.0;
		g->fix.acc_v = u4(p + 44) / 1000.0;
		g->fix.have_acc = true;
		g->fix.speed_kn = i4(p + 60) / 1000.0 / 0.514444;
		g->fix.have_speed = true;
		g->fix.course = i4(p + 64) / 1e5;
		g->fix.have_course = true;
		g->fix.climb_ms = -i4(p + 56) / 1000.0;
		g->fix.have_climb = true;
	}
	g->fix.pdop = u2(p + 76) / 100.0;
	g->fix.from_ubx = true;
	epoch_done(g);
}

static void ubx_dop(gnss_t *g, const uint8_t *p, int len)
{
	if (len < 18)
		return;
	g->fix.pdop = u2(p + 6) / 100.0;
	g->fix.vdop = u2(p + 10) / 100.0;
	g->fix.hdop = u2(p + 12) / 100.0;
}

static void ubx_sat(gnss_t *g, const uint8_t *p, int len, int64_t now)
{
	if (len < 8)
		return;
	int n = p[5];
	if (len < 8 + n * 12)
		return;
	for (int i = 0; i < n; i++) {
		const uint8_t *s = p + 8 + i * 12;
		int sys = ubx_sys(s[0]);
		if (sys < 0 || s[1] == 0)
			continue;
		gnss_sat_t *sat = sat_get(g, sys, s[1]);
		if (!sat)
			continue;
		sat->seen_ms = now;
		sat->snr[0] = s[2];
		sat->snr_ms[0] = now;
		int8_t el = (int8_t)s[3];
		int16_t az = (int16_t)u2(s + 4);
		if (el >= -90 && el <= 90 && !(el == 0 && az == 0)) {
			sat->elev = el;
			sat->azim = az;
		}
		if (u4(s + 8) & 0x08)
			sat->used_ms = now;
	}
}

static void ubx_frame(gnss_t *g, int64_t now)
{
	uint8_t cls = g->ubx[2], id = g->ubx[3];
	int len = u2(g->ubx + 4);
	const uint8_t *p = g->ubx + 6;
	char name[16];
	const char *nm = NULL;
	g->stats.ubx++;
	g->stats.last_ms = now;
	if (cls == 0x01 && id == 0x07) {
		nm = "NAV-PVT";
		ubx_pvt(g, p, len, now);
	} else if (cls == 0x01 && id == 0x35) {
		nm = "NAV-SAT";
		ubx_sat(g, p, len, now);
	} else if (cls == 0x01 && id == 0x04) {
		nm = "NAV-DOP";
		ubx_dop(g, p, len);
	} else if (cls == 0x05) {
		nm = id == 1 ? "ACK-ACK" : "ACK-NAK";
	}
	if (nm)
		snprintf(name, sizeof(name), "%s", nm);
	else
		snprintf(name, sizeof(name), "%02X-%02X", cls, id);
	char line[64];
	snprintf(line, sizeof(line), "UBX %s, %d bytes", name, len);
	log_line(g, line);
	char tn[8];
	snprintf(tn, sizeof(tn), "%.7s", nm ? nm + 4 : name);
	count_type(g, tn);
}

static bool ubx_ok(const gnss_t *g)
{
	int len = u2(g->ubx + 4);
	uint8_t a = 0, b = 0;
	for (int i = 2; i < 6 + len; i++) {
		a += g->ubx[i];
		b += a;
	}
	return a == g->ubx[6 + len] && b == g->ubx[7 + len];
}

int gnss_feed(gnss_t *g, const uint8_t *data, size_t len, int64_t now_ms)
{
	int good = 0;
	g->stats.bytes += len;
	for (size_t i = 0; i < len; i++) {
		uint8_t c = data[i];
		if (g->ubx_len > 0) {
			g->ubx[g->ubx_len++] = c;
			if (g->ubx_len == 2 && c != 0x62) {
				g->ubx_len = c == 0xB5 ? 1 : 0;
				continue;
			}
			if (g->ubx_len == 6) {
				int pl = u2(g->ubx + 4);
				if (pl > (int)sizeof(g->ubx) - 8) {
					g->ubx_len = 0;
					continue;
				}
				g->ubx_need = 8 + pl;
			}
			if (g->ubx_len >= 6 && g->ubx_len == g->ubx_need) {
				if (ubx_ok(g)) {
					ubx_frame(g, now_ms);
					good++;
				} else {
					g->stats.bad++;
				}
				g->ubx_len = 0;
			}
			continue;
		}
		if (c == 0xB5) {
			g->in_line = false;
			g->ubx[0] = c;
			g->ubx_len = 1;
			g->ubx_need = 0;
			continue;
		}
		if (c == '$' || c == '!') {
			g->in_line = true;
			g->line_len = 0;
		}
		if (!g->in_line)
			continue;
		if (c == '\n' || c == '\r') {
			g->line[g->line_len] = 0;
			if (g->line_len > 0 && gnss_line(g, g->line, now_ms))
				good++;
			g->in_line = false;
			continue;
		}
		if (c < 0x20 || c > 0x7e || g->line_len >= GNSS_LOG_LEN - 1) {
			g->in_line = false;
			continue;
		}
		g->line[g->line_len++] = (char)c;
	}
	return good;
}

void gnss_expire(gnss_t *g, int64_t now_ms)
{
	int j = 0;
	for (int i = 0; i < g->nsats; i++) {
		gnss_sat_t *s = &g->sats[i];
		int64_t last = s->seen_ms > s->used_ms ? s->seen_ms : s->used_ms;
		if (now_ms - last > GNSS_SAT_KEEP_MS)
			continue;
		if (j != i)
			g->sats[j] = *s;
		j++;
	}
	g->nsats = j;
}

int gnss_sat_snr(const gnss_sat_t *s, int64_t now_ms)
{
	int best = 0;
	for (int i = 0; i < GNSS_SIGS; i++)
		if (s->snr[i] > best && now_ms - s->snr_ms[i] <= GNSS_SAT_KEEP_MS)
			best = s->snr[i];
	return best;
}

bool gnss_sat_used(const gnss_sat_t *s, int64_t now_ms)
{
	return s->used_ms && now_ms - s->used_ms <= GNSS_USED_KEEP_MS;
}

int gnss_sat_cmp(const void *a, const void *b)
{
	const gnss_sat_t *x = a, *y = b;
	if (x->sys != y->sys)
		return x->sys - y->sys;
	return x->prn - y->prn;
}

void gnss_maidenhead(double lat, double lon, char out[7])
{
	double x = lon + 180.0, y = lat + 90.0;
	if (x < 0)
		x = 0;
	if (x >= 360.0)
		x = 359.9999;
	if (y < 0)
		y = 0;
	if (y >= 180.0)
		y = 179.9999;
	out[0] = (char)('A' + (int)(x / 20.0));
	out[1] = (char)('A' + (int)(y / 10.0));
	out[2] = (char)('0' + (int)(fmod(x, 20.0) / 2.0));
	out[3] = (char)('0' + (int)fmod(y, 10.0));
	out[4] = (char)('a' + (int)(fmod(x, 2.0) * 12.0));
	out[5] = (char)('a' + (int)(fmod(y, 1.0) * 24.0));
	out[6] = 0;
}
