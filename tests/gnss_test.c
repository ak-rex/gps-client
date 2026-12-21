#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "gnss.h"

static int s_fail;

#define CHECK(c)                                                                 \
	do {                                                                     \
		if (!(c)) {                                                      \
			printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);      \
			s_fail++;                                                \
		}                                                                \
	} while (0)

#define NEAR(a, b, eps) CHECK(fabs((double)(a) - (double)(b)) < (eps))

static double fake_now;

static double fake_realtime(void)
{
	return fake_now;
}

static void nmea(char *out, size_t n, const char *body)
{
	unsigned char ck = 0;
	for (const char *p = body; *p; p++)
		ck ^= (unsigned char)*p;
	snprintf(out, n, "$%s*%02X", body, ck);
}

static bool line(gnss_t *g, const char *body, int64_t now)
{
	char buf[200];
	nmea(buf, sizeof(buf), body);
	return gnss_line(g, buf, now);
}

static gnss_sat_t *find(gnss_t *g, int sys, int prn)
{
	for (int i = 0; i < g->nsats; i++)
		if (g->sats[i].sys == sys && g->sats[i].prn == prn)
			return &g->sats[i];
	return NULL;
}

static void put4(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static size_t ubx(uint8_t *out, uint8_t cls, uint8_t id, const uint8_t *pl, int len)
{
	out[0] = 0xB5;
	out[1] = 0x62;
	out[2] = cls;
	out[3] = id;
	out[4] = (uint8_t)len;
	out[5] = (uint8_t)(len >> 8);
	memcpy(out + 6, pl, (size_t)len);
	uint8_t a = 0, b = 0;
	for (int i = 2; i < 6 + len; i++) {
		a += out[i];
		b += a;
	}
	out[6 + len] = a;
	out[7 + len] = b;
	return (size_t)len + 8;
}

static void test_textbook(void)
{
	gnss_t g;
	gnss_init(&g);
	g.realtime = fake_realtime;
	CHECK(gnss_line(&g, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47", 1000));
	NEAR(g.fix.lat, 48.1173, 1e-6);
	NEAR(g.fix.lon, 11.516666667, 1e-6);
	NEAR(g.fix.alt_m, 545.4, 1e-9);
	NEAR(g.fix.geoid_m, 46.9, 1e-9);
	CHECK(g.fix.quality == 1);
	CHECK(g.fix.sats_used == 8);
	NEAR(g.fix.hdop, 0.9, 1e-9);
	CHECK(g.fix.gen == 1);
	CHECK(g.fix.hour == 12 && g.fix.min == 35 && (int)g.fix.sec == 19);

	fake_now = 764426119.0 + 0.25;
	CHECK(gnss_line(&g, "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A", 1100));
	NEAR(g.fix.speed_kn, 22.4, 1e-9);
	NEAR(g.fix.course, 84.4, 1e-9);
	CHECK(g.fix.year == 1994 && g.fix.month == 3 && g.fix.day == 23);
	CHECK(g.fix.have_epoch);
	NEAR(g.fix.epoch, 764426119.0, 1e-6);
	NEAR(g.fix.clock_offset, 0.25, 1e-6);
	CHECK(g.fix.status == 'A');
	CHECK(g.fix.gen == 2);

	CHECK(gnss_line(&g, "$GPGSV,2,1,08,01,40,083,46,02,17,308,41,12,07,344,39,14,22,228,45*75", 1200));
	gnss_sat_t *s = find(&g, SYS_GPS, 14);
	CHECK(s && s->elev == 22 && s->azim == 228 && gnss_sat_snr(s, 1200) == 45);
	CHECK(g.nsats == 4);

	CHECK(!gnss_line(&g, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48", 1300));
	CHECK(g.stats.bad == 1);
	CHECK(g.stats.sentences == 3);
}

static void test_multi_gnss(void)
{
	gnss_t g;
	gnss_init(&g);
	CHECK(line(&g, "GNGSA,A,3,05,13,15,,,,,,,,,,1.8,0.9,1.5,1", 1000));
	CHECK(line(&g, "GNGSA,A,3,07,08,,,,,,,,,,,1.8,0.9,1.5,4", 1000));
	CHECK(line(&g, "BDGSV,1,1,03,07,45,120,38,08,60,200,41,21,10,300,", 1000));
	CHECK(line(&g, "GLGSV,1,1,02,65,30,040,33,80,70,100,40", 1000));
	CHECK(line(&g, "GAGSV,1,1,01,11,25,050,30,7", 1000));
	CHECK(line(&g, "GPGSV,1,1,02,05,30,100,40,13,55,010,42,1", 1010));
	CHECK(line(&g, "GPGSV,1,1,01,05,30,100,33,8", 1020));
	CHECK(g.fix.mode == 3);
	NEAR(g.fix.pdop, 1.8, 1e-9);
	NEAR(g.fix.vdop, 1.5, 1e-9);
	gnss_sat_t *c7 = find(&g, SYS_BEIDOU, 7);
	CHECK(c7 && gnss_sat_used(c7, 1100) && gnss_sat_snr(c7, 1100) == 38);
	gnss_sat_t *c21 = find(&g, SYS_BEIDOU, 21);
	CHECK(c21 && !gnss_sat_used(c21, 1100) && gnss_sat_snr(c21, 1100) == 0 && c21->elev == 10);
	CHECK(find(&g, SYS_GLONASS, 1) && find(&g, SYS_GLONASS, 16));
	CHECK(find(&g, SYS_GALILEO, 11));
	gnss_sat_t *g5 = find(&g, SYS_GPS, 5);
	CHECK(g5 && gnss_sat_used(g5, 1100) && gnss_sat_snr(g5, 1100) == 40 && g5->snr[0] == 40);
	CHECK(find(&g, SYS_GPS, 15) && gnss_sat_used(find(&g, SYS_GPS, 15), 1100));
	CHECK(!gnss_sat_used(g5, 1100 + GNSS_USED_KEEP_MS + 1));
	gnss_expire(&g, 1020 + GNSS_SAT_KEEP_MS + 1);
	CHECK(g.nsats == 0);
}

static void test_prn_ranges(void)
{
	gnss_t g;
	gnss_init(&g);
	CHECK(line(&g, "GNGSA,A,3,02,70,135,203,305,194,,,,,,,2.0,1.0,1.7", 0));
	CHECK(find(&g, SYS_GPS, 2));
	CHECK(find(&g, SYS_GLONASS, 6));
	CHECK(find(&g, SYS_SBAS, 135));
	CHECK(find(&g, SYS_BEIDOU, 3));
	CHECK(find(&g, SYS_GALILEO, 5));
	CHECK(find(&g, SYS_QZSS, 2));
	CHECK(line(&g, "GPGSV,1,1,01,46,20,200,30", 0));
	CHECK(find(&g, SYS_SBAS, 133));
}

static void test_other_sentences(void)
{
	gnss_t g;
	gnss_init(&g);
	g.realtime = fake_realtime;
	fake_now = 1797800000.0;
	CHECK(line(&g, "GNZDA,082710.00,20,12,2026,00,00", 5));
	CHECK(g.fix.have_epoch && g.fix.year == 2026 && g.fix.hour == 8 && g.fix.min == 27);
	CHECK(line(&g, "GPGST,082710.00,1.2,3.0,2.0,45.0,1.5,2.0,3.1", 5));
	CHECK(g.fix.have_acc);
	NEAR(g.fix.acc_h, 2.5, 1e-9);
	NEAR(g.fix.acc_v, 3.1, 1e-9);
	CHECK(line(&g, "GNVTG,123.4,T,,M,5.0,N,9.3,K,A", 5));
	NEAR(g.fix.course, 123.4, 1e-9);
	NEAR(g.fix.speed_kn, 5.0, 1e-9);
	CHECK(line(&g, "GPTXT,01,01,01,ANTENNA OPEN", 5));
	CHECK(!strcmp(g.antenna, "ANTENNA OPEN"));
	CHECK(line(&g, "GNGLL,4042.6000,N,07400.4200,W,082711.00,A,A", 6));
	NEAR(g.fix.lat, 40.71, 1e-9);
	NEAR(g.fix.lon, -74.007, 1e-9);
	CHECK(line(&g, "GNGGA,082712.00,,,,,0,00,99.99,,,,,,", 7));
	CHECK(g.fix.quality == 0);
	CHECK(line(&g, "GNRMC,082712.00,V,,,,,,,201226,,,N", 7));
	CHECK(g.fix.status == 'V');
	CHECK(line(&g, "PCAS02,1000", 8));
	bool found = false;
	for (int i = 0; i < g.ntypes; i++)
		if (!strcmp(g.types[i].name, "PCAS02"))
			found = true;
	CHECK(found);
	CHECK(!strcmp(g.log[(g.log_count - 1) % GNSS_LOG_LINES], "$PCAS02,1000*2E"));
}

static void test_stream_and_ubx(void)
{
	gnss_t g;
	gnss_init(&g);
	uint8_t pvt[92] = {0};
	pvt[4] = 0xEA;
	pvt[5] = 0x07;
	pvt[6] = 12;
	pvt[7] = 20;
	pvt[8] = 14;
	pvt[9] = 30;
	pvt[10] = 5;
	pvt[11] = 0x07;
	pvt[20] = 3;
	pvt[21] = 0x01 | 0x80;
	pvt[23] = 17;
	put4(pvt + 24, (uint32_t)(int32_t)-740060000);
	put4(pvt + 28, (uint32_t)(int32_t)407128000);
	put4(pvt + 32, 20000);
	put4(pvt + 36, 52500);
	put4(pvt + 40, 15);
	put4(pvt + 44, 22);
	put4(pvt + 56, (uint32_t)(int32_t)-500);
	put4(pvt + 60, 2572);
	put4(pvt + 64, 9000000);
	pvt[76] = 120;
	uint8_t sat[8 + 2 * 12] = {0};
	sat[5] = 2;
	sat[8 + 0] = 6;
	sat[8 + 1] = 12;
	sat[8 + 2] = 44;
	sat[8 + 3] = 50;
	sat[8 + 4] = 90;
	sat[8 + 8] = 0x08;
	sat[20 + 0] = 2;
	sat[20 + 1] = 30;
	sat[20 + 2] = 0;
	uint8_t stream[600];
	size_t k = 0;
	const char *junk = "\x01\xffgarbage$GP\xb5";
	memcpy(stream, junk, strlen(junk));
	k += strlen(junk);
	k += ubx(stream + k, 0x01, 0x07, pvt, sizeof(pvt));
	char s[200];
	nmea(s, sizeof(s), "GPGGA,123519,4807.038,N,01131.000,E,2,08,0.9,545.4,M,46.9,M,,");
	k += (size_t)sprintf((char *)stream + k, "%s\r\n", s);
	k += ubx(stream + k, 0x01, 0x35, sat, sizeof(sat));
	stream[k - 1] ^= 0xff;
	k += ubx(stream + k, 0x01, 0x35, sat, sizeof(sat));
	int good = 0;
	for (size_t i = 0; i < k; i += 7)
		good += gnss_feed(&g, stream + i, k - i < 7 ? k - i : 7, 50);
	CHECK(good == 3);
	CHECK(g.stats.ubx == 2);
	CHECK(g.stats.bad == 1);
	CHECK(g.stats.sentences == 1);
	CHECK(g.fix.quality == 2);
	NEAR(g.fix.lat, 48.1173, 1e-6);
	gnss_sat_t *r12 = find(&g, SYS_GLONASS, 12);
	CHECK(r12 && r12->elev == 50 && r12->azim == 90 && gnss_sat_used(r12, 50) && gnss_sat_snr(r12, 50) == 44);
	gnss_sat_t *e30 = find(&g, SYS_GALILEO, 30);
	CHECK(e30 && e30->elev == GNSS_ELEV_NONE && !gnss_sat_used(e30, 50));

	k = ubx(stream, 0x01, 0x07, pvt, sizeof(pvt));
	gnss_init(&g);
	CHECK(gnss_feed(&g, stream, k, 60) == 1);
	NEAR(g.fix.lat, 40.7128, 1e-9);
	NEAR(g.fix.lon, -74.006, 1e-9);
	NEAR(g.fix.alt_m, 52.5, 1e-9);
	NEAR(g.fix.geoid_m, -32.5, 1e-9);
	NEAR(g.fix.acc_h, 0.015, 1e-9);
	NEAR(g.fix.speed_kn, 2.572 / 0.514444, 1e-6);
	NEAR(g.fix.course, 90.0, 1e-9);
	NEAR(g.fix.climb_ms, 0.5, 1e-9);
	CHECK(g.fix.quality == 4);
	CHECK(g.fix.mode == 3 && g.fix.sats_used == 17);
	CHECK(g.fix.year == 2026 && g.fix.month == 12 && g.fix.day == 20 && g.fix.hour == 14);
	CHECK(g.fix.have_epoch);
	NEAR(g.fix.pdop, 1.2, 1e-9);
}

static void test_maidenhead(void)
{
	char m[7];
	gnss_maidenhead(41.714775, -72.727260, m);
	CHECK(!strcmp(m, "FN31pr"));
	gnss_maidenhead(-33.8688, 151.2093, m);
	CHECK(!strcmp(m, "QF56od"));
	gnss_maidenhead(90.0, 180.0, m);
	CHECK(!strcmp(m, "RR99xx"));
}

int main(void)
{
	test_textbook();
	test_multi_gnss();
	test_prn_ranges();
	test_other_sentences();
	test_stream_and_ubx();
	test_maidenhead();
	if (s_fail) {
		printf("%d FAILED\n", s_fail);
		return 1;
	}
	printf("ALL PASSED\n");
	return 0;
}
