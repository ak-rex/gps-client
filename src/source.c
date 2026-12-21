#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <linux/serial.h>
#include <netdb.h>
#include <poll.h>
#include <stdarg.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include "gnss.h"
#include "source.h"

#define MAX_PORTS 48
#define PROBE_MS 1500
#define QUIET_MS 10000
#define GPSD_WAIT_MS 5000
#define RESCAN_MS 3000
#define EXT5V "/sys/class/leds/ext_5v_out"

static source_opts_t s_o;
static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;
static char s_status[200];
static bool s_live;
static int s_fd = -1;
static gnss_t s_probe;
static bool s_power_ours;
static char s_power_err[120];

static int64_t mono_ms(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static bool stopping(void)
{
	return s_o.stop && *s_o.stop;
}

static void nap(int ms)
{
	for (int t = 0; t < ms && !stopping(); t += 100)
		usleep(100000);
}

static void status(bool live, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

static void status(bool live, const char *fmt, ...)
{
	char buf[sizeof(s_status)];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	pthread_mutex_lock(&s_lock);
	bool changed = strcmp(buf, s_status) != 0;
	memcpy(s_status, buf, sizeof(buf));
	s_live = live;
	pthread_mutex_unlock(&s_lock);
	if (changed)
		printf("gps-client: %s\n", buf);
}

void source_status(char *out, size_t n)
{
	pthread_mutex_lock(&s_lock);
	snprintf(out, n, "%s", s_status);
	pthread_mutex_unlock(&s_lock);
}

bool source_live(void)
{
	pthread_mutex_lock(&s_lock);
	bool l = s_live;
	pthread_mutex_unlock(&s_lock);
	return l;
}

int source_write(const uint8_t *data, size_t len)
{
	pthread_mutex_lock(&s_lock);
	int fd = s_fd;
	ssize_t r = fd >= 0 ? write(fd, data, len) : -1;
	pthread_mutex_unlock(&s_lock);
	return r == (ssize_t)len ? 0 : -1;
}

static speed_t speed_for(int baud)
{
	switch (baud) {
	case 4800:
		return B4800;
	case 9600:
		return B9600;
	case 19200:
		return B19200;
	case 38400:
		return B38400;
	case 57600:
		return B57600;
	case 115200:
		return B115200;
	case 230400:
		return B230400;
	case 460800:
		return B460800;
	case 921600:
		return B921600;
	default:
		return 0;
	}
}

static bool set_baud(int fd, int baud)
{
	struct termios t;
	speed_t sp = speed_for(baud);
	if (!sp || tcgetattr(fd, &t) < 0)
		return false;
	cfmakeraw(&t);
	t.c_cflag |= CLOCAL | CREAD;
	t.c_cflag &= ~(tcflag_t)(CRTSCTS | HUPCL | CSTOPB);
	t.c_cc[VMIN] = 0;
	t.c_cc[VTIME] = 0;
	cfsetispeed(&t, sp);
	cfsetospeed(&t, sp);
	if (tcsetattr(fd, TCSANOW, &t) < 0)
		return false;
	tcflush(fd, TCIFLUSH);
	return true;
}

static int open_port(const char *path, int *err)
{
	int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
	if (fd < 0) {
		*err = errno;
		return -1;
	}
	struct termios t;
	if (tcgetattr(fd, &t) < 0) {
		*err = errno;
		close(fd);
		return -1;
	}
	if (!strncmp(path, "/dev/ttyS", 9)) {
		struct serial_struct ss;
		if (ioctl(fd, TIOCGSERIAL, &ss) == 0 && ss.type == PORT_UNKNOWN) {
			*err = ENODEV;
			close(fd);
			return -1;
		}
	}
	int ld = N_TTY;
	if (ioctl(fd, TIOCGETD, &ld) == 0 && ld != N_TTY) {
		*err = EBUSY;
		close(fd);
		return -1;
	}
	ioctl(fd, TIOCEXCL);
	return fd;
}

static int read_for(int fd, int ms, gnss_t *g, size_t *bytes, int want)
{
	uint8_t buf[1024];
	int good = 0;
	int64_t end = mono_ms() + ms;
	while (!stopping()) {
		int64_t left = end - mono_ms();
		if (left <= 0)
			break;
		struct pollfd p = {.fd = fd, .events = POLLIN};
		int r = poll(&p, 1, (int)(left > 200 ? 200 : left));
		if (r < 0 && errno != EINTR)
			return -1;
		if (r <= 0)
			continue;
		if (p.revents & (POLLERR | POLLHUP | POLLNVAL))
			return -1;
		ssize_t n = read(fd, buf, sizeof(buf));
		if (n < 0 && errno != EAGAIN && errno != EINTR)
			return -1;
		if (n <= 0)
			continue;
		*bytes += (size_t)n;
		good += gnss_feed(g, buf, (size_t)n, mono_ms());
		if (good >= want)
			break;
	}
	return good;
}

static int probe(int fd, const char *path, int forced)
{
	int bauds[] = {9600, 115200, 38400, 57600, 19200, 4800, 230400, 460800};
	int nb = forced ? 1 : (int)(sizeof(bauds) / sizeof(bauds[0]));
	if (!forced && s_o.saved_port && s_o.saved_baud && speed_for(s_o.saved_baud)) {
		char real[256];
		if (realpath(s_o.saved_port, real) && !strcmp(real, path)) {
			for (int i = 0; i < nb; i++) {
				if (bauds[i] == s_o.saved_baud) {
					bauds[i] = bauds[0];
					bauds[0] = s_o.saved_baud;
				}
			}
		}
	}
	for (int i = 0; i < nb && !stopping(); i++) {
		int baud = forced ? forced : bauds[i];
		if (!set_baud(fd, baud))
			continue;
		status(false, "looking for a GPS: %s at %d baud", path, baud);
		gnss_init(&s_probe);
		size_t bytes = 0;
		int good = read_for(fd, PROBE_MS, &s_probe, &bytes, 2);
		if (good < 0)
			return -1;
		if (good >= 2)
			return baud;
		if (i == 0 && bytes == 0 && !forced)
			return 0;
	}
	return 0;
}

static void run_fd(int fd, const char *what, bool live)
{
	uint8_t buf[2048];
	int64_t last = mono_ms();
	status(live, "%s", what);
	while (!stopping()) {
		struct pollfd p = {.fd = fd, .events = POLLIN};
		int r = poll(&p, 1, 500);
		if (r < 0 && errno != EINTR)
			break;
		if (r > 0) {
			if (p.revents & (POLLERR | POLLHUP | POLLNVAL) && !(p.revents & POLLIN))
				break;
			ssize_t n = read(fd, buf, sizeof(buf));
			if (n == 0 || (n < 0 && errno != EAGAIN && errno != EINTR))
				break;
			if (n > 0 && s_o.feed(buf, (size_t)n) > 0)
				last = mono_ms();
		}
		if (mono_ms() - last > QUIET_MS) {
			status(false, "no data from %s for %d s, looking again", what, QUIET_MS / 1000);
			return;
		}
	}
	status(false, "lost %s, looking again", what);
}

static bool use_port(const char *path, int forced, char *why, size_t why_n)
{
	int err = 0;
	int fd = open_port(path, &err);
	if (fd < 0) {
		if (err == EACCES && why[0] == 0)
			snprintf(why, why_n, "no permission for %s (add your user to the dialout group)", path);
		else if (err == EBUSY && why[0] == 0)
			snprintf(why, why_n, "%s is in use by another program", path);
		else if (s_o.device && (err == ENOENT || err == ENODEV || err == ENXIO))
			snprintf(why, why_n, "%s isn't there (unplugged?)", path);
		else if (s_o.device)
			snprintf(why, why_n, "can't open %s: %s", path, strerror(err));
		return false;
	}
	int baud = probe(fd, path, forced);
	if (baud <= 0) {
		close(fd);
		return false;
	}
	if (s_o.found)
		s_o.found(path, baud);
	pthread_mutex_lock(&s_lock);
	s_fd = fd;
	pthread_mutex_unlock(&s_lock);
	char what[200];
	snprintf(what, sizeof(what), "%s at %d baud", path, baud);
	run_fd(fd, what, true);
	pthread_mutex_lock(&s_lock);
	s_fd = -1;
	pthread_mutex_unlock(&s_lock);
	close(fd);
	return true;
}

static void add_port(char ports[][256], int *n, const char *path)
{
	char real[256];
	if (!realpath(path, real))
		return;
	for (int i = 0; i < *n; i++)
		if (!strcmp(ports[i], real))
			return;
	if (*n < MAX_PORTS)
		snprintf(ports[(*n)++], 256, "%s", real);
}

static int list_ports(char ports[][256])
{
	static const char *const pats[] = {"/dev/ttyACM*", "/dev/ttyUSB*", "/dev/ttyAMA*", "/dev/ttyS*"};
	int n = 0;
	if (s_o.saved_port && s_o.saved_port[0])
		add_port(ports, &n, s_o.saved_port);
	add_port(ports, &n, "/dev/serial0");
	add_port(ports, &n, "/dev/serial1");
	for (size_t p = 0; p < sizeof(pats) / sizeof(pats[0]); p++) {
		glob_t gl;
		if (glob(pats[p], 0, NULL, &gl) != 0)
			continue;
		for (size_t i = 0; i < gl.gl_pathc; i++)
			add_port(ports, &n, gl.gl_pathv[i]);
		globfree(&gl);
	}
	return n;
}

static int tcp_connect(const char *hostport, int timeout_ms)
{
	char host[256], port[16] = "2947";
	snprintf(host, sizeof(host), "%s", hostport);
	char *c = strrchr(host, ':');
	if (host[0] == '[') {
		char *e = strchr(host, ']');
		if (e) {
			if (e[1] == ':')
				snprintf(port, sizeof(port), "%s", e + 2);
			*e = 0;
			memmove(host, host + 1, strlen(host));
		}
	} else if (c && strchr(host, ':') == c) {
		snprintf(port, sizeof(port), "%s", c + 1);
		*c = 0;
	}
	struct addrinfo hints = {.ai_socktype = SOCK_STREAM}, *res, *ai;
	if (getaddrinfo(host, port, &hints, &res) != 0)
		return -1;
	int fd = -1;
	for (ai = res; ai; ai = ai->ai_next) {
		fd = socket(ai->ai_family, ai->ai_socktype | SOCK_NONBLOCK | SOCK_CLOEXEC, ai->ai_protocol);
		if (fd < 0)
			continue;
		if (connect(fd, ai->ai_addr, ai->ai_addrlen) == 0)
			break;
		if (errno == EINPROGRESS) {
			struct pollfd p = {.fd = fd, .events = POLLOUT};
			int e = 0;
			socklen_t el = sizeof(e);
			if (poll(&p, 1, timeout_ms) == 1 && getsockopt(fd, SOL_SOCKET, SO_ERROR, &e, &el) == 0 && e == 0)
				break;
		}
		close(fd);
		fd = -1;
	}
	freeaddrinfo(res);
	return fd;
}

static bool gpsd_run(const char *hostport, bool forced)
{
	int fd = tcp_connect(hostport, forced ? 5000 : 300);
	if (fd < 0) {
		if (forced)
			status(false, "can't connect to gpsd at %s, retrying", hostport);
		return false;
	}
	static const char watch[] = "?WATCH={\"enable\":true,\"nmea\":true}\n";
	if (write(fd, watch, sizeof(watch) - 1) != (ssize_t)(sizeof(watch) - 1)) {
		close(fd);
		return false;
	}
	gnss_init(&s_probe);
	size_t bytes = 0;
	status(false, "gpsd %s: waiting for a GPS", hostport);
	uint8_t buf[2048];
	int64_t end = mono_ms() + GPSD_WAIT_MS;
	bool seen = false;
	while (!stopping() && (forced || mono_ms() < end)) {
		struct pollfd p = {.fd = fd, .events = POLLIN};
		if (poll(&p, 1, 300) <= 0)
			continue;
		ssize_t n = read(fd, buf, sizeof(buf));
		if (n <= 0)
			break;
		bytes += (size_t)n;
		if (s_o.feed(buf, (size_t)n) > 0) {
			seen = true;
			break;
		}
	}
	if (!seen) {
		close(fd);
		if (forced)
			status(false, "gpsd %s: no GPS, retrying", hostport);
		return false;
	}
	char what[300];
	snprintf(what, sizeof(what), "gpsd %s", hostport);
	run_fd(fd, what, true);
	close(fd);
	return true;
}

static bool nmea_time(const char *line, char out[16])
{
	const char *p = strstr(line, "GGA,");
	if (!p)
		p = strstr(line, "RMC,");
	if (!p)
		return false;
	p += 4;
	size_t n = strcspn(p, ",");
	if (n == 0 || n >= 16)
		return false;
	memcpy(out, p, n);
	out[n] = 0;
	return true;
}

static void replay(const char *path)
{
	FILE *f = fopen(path, "r");
	if (!f) {
		status(false, "can't open %s: %s", path, strerror(errno));
		nap(RESCAN_MS);
		return;
	}
	char line[512], last[16] = "", t[16];
	bool timed = false;
	status(false, "replaying %s", path);
	while (!stopping()) {
		if (!fgets(line, sizeof(line), f)) {
			if (!timed)
				nap(1000);
			rewind(f);
			last[0] = 0;
			continue;
		}
		if (nmea_time(line, t)) {
			timed = true;
			if (last[0] && strcmp(t, last) != 0)
				usleep((useconds_t)(1e6 / s_o.speed));
			snprintf(last, sizeof(last), "%s", t);
		} else if (!timed) {
			usleep(20000);
		}
		size_t n = strlen(line);
		while (n && (line[n - 1] == '\n' || line[n - 1] == '\r'))
			line[--n] = 0;
		line[n++] = '\r';
		line[n++] = '\n';
		s_o.feed((const uint8_t *)line, n);
	}
	fclose(f);
}

static void *source_thread(void *arg)
{
	(void)arg;
	static char ports[MAX_PORTS][256];
	while (!stopping()) {
		if (s_o.file) {
			replay(s_o.file);
			continue;
		}
		if (s_o.gpsd) {
			if (!gpsd_run(s_o.gpsd, true))
				nap(RESCAN_MS);
			continue;
		}
		char why[200] = "";
		if (s_o.device) {
			if (!use_port(s_o.device, s_o.baud, why, sizeof(why))) {
				status(false, "%s", why[0] ? why : "no GPS data on that port");
				nap(RESCAN_MS);
			}
			continue;
		}
		if (gpsd_run("localhost:2947", false))
			continue;
		int n = list_ports(ports);
		bool used = false;
		for (int i = 0; i < n && !stopping() && !used; i++)
			used = use_port(ports[i], s_o.baud, why, sizeof(why));
		if (!used) {
			if (s_power_err[0])
				status(false, "no GPS found: %s", s_power_err);
			else if (why[0])
				status(false, "no GPS found: %s", why);
			else
				status(false, "no GPS found (checked %d serial port%s)", n, n == 1 ? "" : "s");
			nap(RESCAN_MS);
		}
	}
	return NULL;
}

static int read_num(const char *path)
{
	FILE *f = fopen(path, "r");
	if (!f)
		return -1;
	int v = -1;
	if (fscanf(f, "%d", &v) != 1)
		v = -1;
	fclose(f);
	return v;
}

static bool write_num(const char *path, int v)
{
	FILE *f = fopen(path, "w");
	if (!f)
		return false;
	fprintf(f, "%d\n", v);
	return fclose(f) == 0;
}

static void power_on(void)
{
	int now = read_num(EXT5V "/brightness");
	if (now < 0)
		return;
	if (now > 0) {
		printf("gps-client: Cap 5 V already on\n");
		return;
	}
	int max = read_num(EXT5V "/max_brightness");
	if (!write_num(EXT5V "/brightness", max > 0 ? max : 1)) {
		snprintf(s_power_err, sizeof(s_power_err), "can't switch the Cap 5 V on (%s): add your user to the gpio group", strerror(errno));
		fprintf(stderr, "gps-client: %s\n", s_power_err);
		return;
	}
	s_power_ours = true;
	printf("gps-client: Cap 5 V switched on\n");
}

void source_stop(void)
{
	if (!s_power_ours)
		return;
	s_power_ours = false;
	if (write_num(EXT5V "/brightness", 0))
		printf("gps-client: Cap 5 V switched off\n");
}

bool source_start(const source_opts_t *opts)
{
	s_o = *opts;
	if (s_o.speed <= 0)
		s_o.speed = 1.0;
	status(false, "starting");
	if (!s_o.file && !s_o.gpsd)
		power_on();
	pthread_t th;
	if (pthread_create(&th, NULL, source_thread, NULL) != 0)
		return false;
	pthread_detach(th);
	return true;
}
