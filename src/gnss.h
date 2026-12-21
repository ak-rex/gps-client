#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
	SYS_GPS,
	SYS_GLONASS,
	SYS_GALILEO,
	SYS_BEIDOU,
	SYS_QZSS,
	SYS_NAVIC,
	SYS_SBAS,
	SYS_COUNT,
};

#define GNSS_MAX_SATS 160
#define GNSS_SIGS 4
#define GNSS_LOG_LINES 256
#define GNSS_LOG_LEN 128
#define GNSS_TYPES 32
#define GNSS_ELEV_NONE (-99)
#define GNSS_SAT_KEEP_MS 10000
#define GNSS_USED_KEEP_MS 3000

typedef struct {
	uint8_t sys;
	uint16_t prn;
	int16_t elev;
	int16_t azim;
	uint8_t snr[GNSS_SIGS];
	int64_t snr_ms[GNSS_SIGS];
	int64_t seen_ms;
	int64_t used_ms;
} gnss_sat_t;

typedef struct {
	bool have_pos;
	double lat;
	double lon;
	bool have_alt;
	double alt_m;
	bool have_geoid;
	double geoid_m;
	bool have_speed;
	double speed_kn;
	bool have_course;
	double course;
	bool have_climb;
	double climb_ms;
	int quality;
	int mode;
	char status;
	char pos_mode;
	int sats_used;
	double hdop;
	double pdop;
	double vdop;
	bool have_acc;
	double acc_h;
	double acc_v;
	bool have_time;
	int hour;
	int min;
	double sec;
	bool have_date;
	int year;
	int month;
	int day;
	bool have_epoch;
	double epoch;
	int64_t epoch_ms;
	double clock_offset;
	int64_t fix_ms;
	uint32_t gen;
	bool from_ubx;
} gnss_fix_t;

typedef struct {
	char name[8];
	uint32_t count;
} gnss_type_t;

typedef struct {
	uint32_t sentences;
	uint32_t ubx;
	uint32_t bad;
	uint64_t bytes;
	int64_t last_ms;
} gnss_stats_t;

typedef struct {
	gnss_fix_t fix;
	gnss_sat_t sats[GNSS_MAX_SATS];
	int nsats;
	char log[GNSS_LOG_LINES][GNSS_LOG_LEN];
	uint32_t log_count;
	gnss_type_t types[GNSS_TYPES];
	int ntypes;
	gnss_stats_t stats;
	char antenna[48];
	char text[96];
	char line[GNSS_LOG_LEN];
	int line_len;
	bool in_line;
	uint8_t ubx[1032];
	int ubx_len;
	int ubx_need;
	int64_t pending_ms;
	bool pending_pos;
	double (*realtime)(void);
} gnss_t;

void gnss_init(gnss_t *g);
int gnss_feed(gnss_t *g, const uint8_t *data, size_t len, int64_t now_ms);
bool gnss_line(gnss_t *g, const char *line, int64_t now_ms);
void gnss_expire(gnss_t *g, int64_t now_ms);
const char *gnss_sys_name(int sys);
char gnss_sys_letter(int sys);
int gnss_sat_snr(const gnss_sat_t *s, int64_t now_ms);
bool gnss_sat_used(const gnss_sat_t *s, int64_t now_ms);
void gnss_maidenhead(double lat, double lon, char out[7]);
int gnss_sat_cmp(const void *a, const void *b);
