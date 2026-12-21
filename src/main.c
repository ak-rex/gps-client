#define _GNU_SOURCE
#include <errno.h>
#include <getopt.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "lvgl.h"
#include "display.h"
#include "gnss.h"
#include "source.h"
#include "tiles.h"
#include "ui.h"

#ifndef VERSION
#define VERSION "dev"
#endif

#define MAPS_SYSTEM "/usr/share/gps-client/maps"
#define DATA_USER ".local/share/gps-client"
#define TRACKS_USER "gps-tracks"
#define CONTACT "+https://github.com/ak-rex"

static gnss_t s_gnss;
static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;
static volatile sig_atomic_t s_stop;
static ui_config_t s_cfg;
static char s_settings[512];
static char s_saved_port[256];
static int s_saved_baud;

static int64_t mono_ms(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static uint32_t tick_ms(void)
{
	return (uint32_t)mono_ms();
}

static void on_signal(int sig)
{
	s_stop = sig;
}

static void quit(void)
{
	s_stop = SIGTERM;
}

static int feed(const uint8_t *data, size_t len)
{
	pthread_mutex_lock(&s_lock);
	int good = gnss_feed(&s_gnss, data, len, mono_ms());
	pthread_mutex_unlock(&s_lock);
	return good;
}

static void snapshot(gnss_t *out, char *source, size_t source_n, bool *live)
{
	pthread_mutex_lock(&s_lock);
	gnss_expire(&s_gnss, mono_ms());
	*out = s_gnss;
	pthread_mutex_unlock(&s_lock);
	source_status(source, source_n);
	*live = source_live();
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

static void load_settings(void)
{
	FILE *f = fopen(s_settings, "r");
	if (!f)
		return;
	char line[400];
	while (fgets(line, sizeof(line), f)) {
		line[strcspn(line, "\r\n")] = 0;
		if (!strncmp(line, "port=", 5))
			snprintf(s_saved_port, sizeof(s_saved_port), "%.255s", line + 5);
		else if (!strncmp(line, "baud=", 5))
			s_saved_baud = atoi(line + 5);
	}
	fclose(f);
}

static void found(const char *port, int baud)
{
	if (!s_settings[0] || (!strcmp(port, s_saved_port) && baud == s_saved_baud))
		return;
	snprintf(s_saved_port, sizeof(s_saved_port), "%s", port);
	s_saved_baud = baud;
	char dir[512], part[530];
	snprintf(dir, sizeof(dir), "%s", s_settings);
	char *slash = strrchr(dir, '/');
	if (slash) {
		*slash = 0;
		make_path(dir);
	}
	snprintf(part, sizeof(part), "%s.part", s_settings);
	FILE *f = fopen(part, "w");
	if (!f)
		return;
	fprintf(f, "port=%s\nbaud=%d\n", port, baud);
	if (fclose(f) == 0)
		rename(part, s_settings);
	else
		unlink(part);
}

static int set_clock(double epoch, char *msg, size_t msg_n)
{
	struct timespec ts;
	ts.tv_sec = (time_t)epoch;
	ts.tv_nsec = (long)((epoch - (double)ts.tv_sec) * 1e9);
	if (clock_settime(CLOCK_REALTIME, &ts) == 0) {
		snprintf(msg, msg_n, "clock set from GPS");
		return 0;
	}
	if (errno == EPERM)
		snprintf(msg, msg_n, "needs root to set the clock");
	else
		snprintf(msg, msg_n, "can't set the clock: %s", strerror(errno));
	return -1;
}

static void usage(FILE *f)
{
	fprintf(f,
		"Usage: gps-client [options]\n"
		"GPS and GNSS receiver monitor: fix, sky view, signal levels, map and raw data.\n"
		"With no options it finds the GPS itself: gpsd on this computer if it's running,\n"
		"else every serial port (USB dongles, the uConsole AIO board's UART) at the usual baud rates.\n"
		"  -d, --device PORT    use this serial port only, e.g. /dev/ttyS0\n"
		"  -b, --baud N         use this baud rate only (default: found by itself)\n"
		"  -g, --gpsd [HOST[:PORT]]  read from gpsd (default localhost:2947)\n"
		"  -i, --file FILE      replay an NMEA log, at its own pace, over and over\n"
		"  -x, --speed N        replay N times faster (default 1)\n"
		"  -m, --maps DIR       folder of map styles\n"
		"  -s, --style NAME     map style (default: the first one in the maps folder, else osm)\n"
		"  -t, --tracks DIR     where recordings go (default ~/gps-tracks)\n"
		"  -o, --offline        no internet: no map downloads\n"
		"  -w, --window         open a window (the default with a desktop)\n"
		"  -W, --size WxH       window size (default 1024x600)\n"
		"  -f, --fullscreen     draw on the framebuffer (the default with no desktop)\n"
		"  -F, --fb DEV         framebuffer device (default /dev/fb0)\n"
		"  -R, --rotate DEG     0, 90, 180 or 270 (default: same as the console)\n"
		"  -V, --version, -h, --help\n"
		"Keys: 1-5 or Tab tabs, R record, arrows move the map or scroll, + - zoom,\n"
		"Enter re-centre, Space pause the console, C clear, A about, Q or Esc quit.\n"
		"The port and baud rate that worked are kept in ~/.local/share/gps-client/settings\n"
		"and tried first next time.\n");
}

int main(int argc, char **argv)
{
	static const struct option longs[] = {
		{"device", required_argument, NULL, 'd'},
		{"baud", required_argument, NULL, 'b'},
		{"gpsd", optional_argument, NULL, 'g'},
		{"file", required_argument, NULL, 'i'},
		{"speed", required_argument, NULL, 'x'},
		{"maps", required_argument, NULL, 'm'},
		{"style", required_argument, NULL, 's'},
		{"tracks", required_argument, NULL, 't'},
		{"offline", no_argument, NULL, 'o'},
		{"window", no_argument, NULL, 'w'},
		{"size", required_argument, NULL, 'W'},
		{"fullscreen", no_argument, NULL, 'f'},
		{"fb", required_argument, NULL, 'F'},
		{"rotate", required_argument, NULL, 'R'},
		{"version", no_argument, NULL, 'V'},
		{"help", no_argument, NULL, 'h'},
		{NULL, 0, NULL, 0},
	};
	display_opts_t dopts = {
		.mode = DISPLAY_AUTO,
		.win_w = 1024,
		.win_h = 600,
		.fb = "/dev/fb0",
		.rotate = -1,
	};
	source_opts_t sopts = {0};
	bool online = true;
	int c;

	sopts.speed = 1.0;
	while ((c = getopt_long(argc, argv, "d:b:g::i:x:m:s:t:owW:fF:R:Vh", longs, NULL)) != -1) {
		switch (c) {
		case 'd':
			sopts.device = optarg;
			break;
		case 'b':
			sopts.baud = atoi(optarg);
			if (sopts.baud != 4800 && sopts.baud != 9600 && sopts.baud != 19200 && sopts.baud != 38400 &&
				sopts.baud != 57600 && sopts.baud != 115200 && sopts.baud != 230400 && sopts.baud != 460800 &&
				sopts.baud != 921600) {
				fprintf(stderr, "gps-client: --baud wants 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800 or 921600\n");
				return 1;
			}
			break;
		case 'g':
			if (!optarg && optind < argc && argv[optind][0] != '-')
				optarg = argv[optind++];
			sopts.gpsd = optarg && optarg[0] ? optarg : "localhost:2947";
			break;
		case 'i':
			sopts.file = optarg;
			break;
		case 'x':
			sopts.speed = atof(optarg);
			if (sopts.speed <= 0 || sopts.speed > 100) {
				fprintf(stderr, "gps-client: --speed wants a number from 0.1 to 100\n");
				return 1;
			}
			break;
		case 'm':
			snprintf(s_cfg.maps_dir, sizeof(s_cfg.maps_dir), "%s", optarg);
			break;
		case 's':
			snprintf(s_cfg.style, sizeof(s_cfg.style), "%s", optarg);
			break;
		case 't':
			snprintf(s_cfg.tracks_dir, sizeof(s_cfg.tracks_dir), "%s", optarg);
			break;
		case 'o':
			online = false;
			break;
		case 'w':
			dopts.mode = DISPLAY_WINDOW;
			break;
		case 'W':
			if (sscanf(optarg, "%dx%d", &dopts.win_w, &dopts.win_h) != 2 || dopts.win_w < 320 || dopts.win_h < 170) {
				fprintf(stderr, "gps-client: --size wants WxH, at least 320x170\n");
				return 1;
			}
			break;
		case 'f':
			dopts.mode = DISPLAY_FULLSCREEN;
			break;
		case 'F':
			dopts.fb = optarg;
			break;
		case 'R':
			dopts.rotate = atoi(optarg);
			if (dopts.rotate != 0 && dopts.rotate != 90 && dopts.rotate != 180 && dopts.rotate != 270) {
				fprintf(stderr, "gps-client: --rotate wants 0, 90, 180 or 270\n");
				return 1;
			}
			break;
		case 'V':
			printf("gps-client %s\n", VERSION);
			return 0;
		case 'h':
			usage(stdout);
			return 0;
		default:
			usage(stderr);
			return 1;
		}
	}
	if (optind < argc) {
		usage(stderr);
		return 1;
	}
	if ((sopts.device ? 1 : 0) + (sopts.gpsd ? 1 : 0) + (sopts.file ? 1 : 0) > 1) {
		fprintf(stderr, "gps-client: use only one of --device, --gpsd and --file\n");
		return 1;
	}

	const char *home = getenv("HOME");
	if (home) {
		snprintf(s_settings, sizeof(s_settings), "%s/%s/settings", home, DATA_USER);
		load_settings();
	}
	if (!s_cfg.maps_dir[0]) {
		struct stat sb;
		snprintf(s_cfg.maps_dir, sizeof(s_cfg.maps_dir), "%s/%s/maps", home ? home : "", DATA_USER);
		if (home && online)
			make_path(s_cfg.maps_dir);
		if (!home || stat(s_cfg.maps_dir, &sb) != 0 || !S_ISDIR(sb.st_mode))
			snprintf(s_cfg.maps_dir, sizeof(s_cfg.maps_dir), "%s", MAPS_SYSTEM);
	}
	if (!s_cfg.tracks_dir[0])
		snprintf(s_cfg.tracks_dir, sizeof(s_cfg.tracks_dir), "%s/%s", home ? home : "/tmp", TRACKS_USER);

	setvbuf(stdout, NULL, _IOLBF, 0);
	struct sigaction sa;
	memset(&sa, 0, sizeof(sa));
	sa.sa_handler = on_signal;
	sigaction(SIGINT, &sa, NULL);
	sigaction(SIGTERM, &sa, NULL);
	sigaction(SIGHUP, &sa, NULL);
	signal(SIGPIPE, SIG_IGN);
	atexit(display_stop);

	gnss_init(&s_gnss);
	if (online && access(s_cfg.maps_dir, W_OK) == 0) {
		char key[512];
		snprintf(key, sizeof(key), "%s/%s/carto-key.txt", home ? home : "", DATA_USER);
		tiles_start("gps-client/" VERSION " (" CONTACT ")", s_cfg.maps_dir, key);
		s_cfg.tile_source = tiles_source;
		s_cfg.tile_carto = tiles_carto;
		s_cfg.tile_want = tiles_want;
		s_cfg.tile_landed = tiles_landed;
	}
	s_cfg.app = "gps-client " VERSION;
	s_cfg.set_clock = set_clock;
	s_cfg.quit = quit;

	sopts.saved_port = s_saved_port;
	sopts.saved_baud = s_saved_baud;
	sopts.feed = feed;
	sopts.found = found;
	sopts.stop = &s_stop;

	lv_init();
	lv_tick_set_cb(tick_ms);
	if (!display_start(&dopts))
		return 1;
	ui_start(&s_cfg, snapshot);
	if (!source_start(&sopts)) {
		fprintf(stderr, "gps-client: can't start the reader thread\n");
		return 1;
	}
	while (!s_stop) {
		uint32_t wait = lv_timer_handler();
		if (wait < 5)
			wait = 5;
		if (wait > 33)
			wait = 33;
		usleep(wait * 1000);
	}
	ui_stop();
	source_stop();
	display_stop();
	printf("gps-client: stopped\n");
	return 0;
}
