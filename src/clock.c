#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include "clock.h"

#define BUS "org.freedesktop.timedate1", "/org/freedesktop/timedate1", "org.freedesktop.timedate1"
#define TRIES 10

static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;
static bool s_busy;
static bool s_done;
static char s_msg[64];
static double s_goal;

static double read_clock(clockid_t id)
{
	struct timespec ts;
	clock_gettime(id, &ts);
	return (double)ts.tv_sec + ts.tv_nsec / 1e9;
}

static int run(char *const argv[], char *out, size_t out_n)
{
	int fd[2];
	out[0] = 0;
	if (pipe2(fd, O_CLOEXEC) != 0)
		return -1;
	pid_t pid = fork();
	if (pid == 0) {
		int null = open("/dev/null", O_RDWR);
		dup2(null, 0);
		dup2(fd[1], 1);
		dup2(fd[1], 2);
		execvp(argv[0], argv);
		_exit(127);
	}
	close(fd[1]);
	size_t have = 0;
	char buf[256];
	for (;;) {
		ssize_t n = read(fd[0], buf, sizeof(buf));
		if (n < 0 && errno == EINTR)
			continue;
		if (n <= 0)
			break;
		size_t room = out_n - 1 - have;
		size_t k = (size_t)n < room ? (size_t)n : room;
		memcpy(out + have, buf, k);
		have += k;
		out[have] = 0;
	}
	close(fd[0]);
	if (pid < 0)
		return -1;
	int st;
	while (waitpid(pid, &st, 0) < 0)
		if (errno != EINTR)
			return -1;
	return WIFEXITED(st) ? WEXITSTATUS(st) : -1;
}

static int set_ntp(const char *on, char *out, size_t out_n)
{
	char *argv[] = {"busctl", "--system", "--", "call", BUS, "SetNTP", "bb", (char *)on, "false", NULL};
	return run(argv, out, out_n);
}

static int shift(char *out, size_t out_n)
{
	char us[32];
	double off = s_goal + read_clock(CLOCK_MONOTONIC) - read_clock(CLOCK_REALTIME);
	snprintf(us, sizeof(us), "%lld", (long long)(off * 1e6));
	char *argv[] = {"busctl", "--system", "--", "call", BUS, "SetTime", "xbb", us, "true", "false", NULL};
	return run(argv, out, out_n);
}

static void *worker(void *arg)
{
	(void)arg;
	char out[256], ignore[256];
	int r = shift(out, sizeof(out));
	if (r > 0 && strstr(out, "synchronization")) {
		r = set_ntp("false", out, sizeof(out));
		if (r == 0) {
			for (int i = 0; i < TRIES; i++) {
				r = shift(out, sizeof(out));
				if (r == 0 || !strstr(out, "synchronization"))
					break;
				usleep(300000);
			}
			if (set_ntp("true", ignore, sizeof(ignore)) != 0)
				fprintf(stderr, "gps-client: can't turn network time back on: %s\n", ignore);
		}
	}
	if (r != 0)
		fprintf(stderr, "gps-client: can't set the clock: %s\n", r == 127 ? "no busctl" : out);
	pthread_mutex_lock(&s_lock);
	snprintf(s_msg, sizeof(s_msg), "%s", r == 0 ? "clock set from GPS" : "not allowed to set the clock here");
	s_done = true;
	s_busy = false;
	pthread_mutex_unlock(&s_lock);
	return NULL;
}

int clock_set(double epoch, char *msg, size_t msg_n)
{
	struct timespec ts;
	ts.tv_sec = (time_t)epoch;
	ts.tv_nsec = (long)((epoch - (double)ts.tv_sec) * 1e9);
	if (clock_settime(CLOCK_REALTIME, &ts) == 0) {
		snprintf(msg, msg_n, "clock set from GPS");
		return 0;
	}
	if (errno != EPERM) {
		snprintf(msg, msg_n, "can't set the clock: %s", strerror(errno));
		return -1;
	}
	snprintf(msg, msg_n, "setting the clock");
	pthread_mutex_lock(&s_lock);
	bool busy = s_busy;
	if (!busy) {
		s_busy = true;
		s_done = false;
		s_goal = epoch - read_clock(CLOCK_MONOTONIC);
	}
	pthread_mutex_unlock(&s_lock);
	if (busy)
		return 0;
	pthread_t t;
	if (pthread_create(&t, NULL, worker, NULL) != 0) {
		pthread_mutex_lock(&s_lock);
		s_busy = false;
		pthread_mutex_unlock(&s_lock);
		snprintf(msg, msg_n, "can't set the clock");
		return -1;
	}
	pthread_detach(t);
	return 0;
}

bool clock_result(char *msg, size_t msg_n)
{
	pthread_mutex_lock(&s_lock);
	bool done = s_done;
	if (done)
		snprintf(msg, msg_n, "%s", s_msg);
	s_done = false;
	pthread_mutex_unlock(&s_lock);
	return done;
}
