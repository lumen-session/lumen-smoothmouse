// The buttons lumen-smoothmouse passes on, tried on pipes in place of the mice and
// of the virtual mouse: no device is opened, and nothing is ever grabbed.
#define _GNU_SOURCE
#include <linux/input.h>
#include <linux/uinput.h>
#include <stdint.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <fcntl.h>
#include <stddef.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

// What the kernel would say of each pipe: the buttons down now, and whether it
// was asked to be grabbed
static unsigned long keys_now[1024][(KEY_CNT / (8 * sizeof(long))) + 1];
static int grabbed[1024];
// The keys the virtual device was declared to have
static bool declared[KEY_CNT];

static int test_ioctl(int fd, unsigned long request, ...) {
	va_list ap;
	va_start(ap, request);
	void *arg = va_arg(ap, void *);
	va_end(ap);
	if (request == UI_SET_KEYBIT) {
		declared[(int)(intptr_t)arg] = true;
		return 0;
	}
	if (_IOC_TYPE(request) == UINPUT_IOCTL_BASE) {
		return 0;
	}
	if (request == EVIOCGRAB) {
		grabbed[fd] = arg != NULL;
		return 0;
	}
	if (_IOC_TYPE(request) == 'E' && _IOC_NR(request) == _IOC_NR(EVIOCGKEY(0))) {
		size_t n = _IOC_SIZE(request);
		memcpy(arg, keys_now[fd], n < sizeof(*keys_now) ? n : sizeof(*keys_now));
		return (int)n;
	}
	return -1;
}

// Nothing is ever opened for real: /dev/uinput is a pipe
static int test_open(const char *path, int flags, ...) {
	(void)path;
	(void)flags;
	int p[2];
	return pipe2(p, O_NONBLOCK) ? -1 : p[1];
}

#define ioctl test_ioctl
#define open test_open
#define main smoothmouse_main
#include "../../tools/lumen-smoothmouse/lumen-smoothmouse.c"
#undef main
#undef ioctl
#undef open

static int out; // what the virtual mouse was sent
static int fails;

static void check(bool ok, const char *what) {
	printf("%s - %s\n", ok ? "ok" : "not ok", what);
	fails += !ok;
}

// The presses (1) and releases (0) of BTN_LEFT sent since the last call, as text
static const char *sent(void) {
	static char text[64];
	struct input_event ev;
	size_t n = 0;
	while (read(out, &ev, sizeof(ev)) == sizeof(ev)) {
		if (ev.type == EV_KEY && ev.code == BTN_LEFT && n + 1 < sizeof(text)) {
			text[n++] = ev.value ? '1' : '0';
		}
	}
	text[n] = '\0';
	return text;
}

// The key events sent since the last call, as "code:value " text
static const char *sent_keys(void) {
	static char text[256];
	struct input_event ev;
	size_t n = 0;
	text[0] = '\0';
	while (read(out, &ev, sizeof(ev)) == sizeof(ev)) {
		if (ev.type == EV_KEY && n + 16 < sizeof(text)) {
			n += (size_t)snprintf(text + n, sizeof(text) - n, "%d:%d ", ev.code, ev.value);
		}
	}
	return text;
}

static bool sent_is(const char *fmt, int code) {
	char want[64];
	snprintf(want, sizeof(want), fmt, code, code, code);
	return !strcmp(sent_keys(), want);
}

static void key_down(int fd, int code, bool on) {
	unsigned long bit = 1UL << (code % (8 * sizeof(long)));
	if (on) {
		keys_now[fd][code / (8 * sizeof(long))] |= bit;
	} else {
		keys_now[fd][code / (8 * sizeof(long))] &= ~bit;
	}
}

// What the service manager would be told, on an abstract socket of the test's own
static void check_service_manager(void) {
	struct sockaddr_un addr = {.sun_family = AF_UNIX};
	char name[64];
	snprintf(name, sizeof(name), "@smoothmouse-unit-%d", (int)getpid());
	memcpy(addr.sun_path + 1, name + 1, strlen(name) - 1);
	int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0);
	if (fd < 0 || bind(fd, (struct sockaddr *)&addr,
	                   (socklen_t)(offsetof(struct sockaddr_un, sun_path) + strlen(name)))) {
		check(false, "a socket to be notified on");
		return;
	}
	char got[64] = "";
	setenv("NOTIFY_SOCKET", name, 1);
	notify_manager("READY=1");
	ssize_t n = recv(fd, got, sizeof(got) - 1, 0);
	check(n == 7 && !strcmp(got, "READY=1"), "the service manager is told over NOTIFY_SOCKET");
	unsetenv("NOTIFY_SOCKET");
	notify_manager("READY=1");
	check(recv(fd, got, sizeof(got), 0) < 0, "and nobody is, without one");
	close(fd);

	unsetenv("WATCHDOG_PID");
	unsetenv("WATCHDOG_USEC");
	check(watchdog_period() == 0, "no watchdog unless asked for");
	setenv("WATCHDOG_USEC", "10000000", 1);
	check(watchdog_period() == 5000000000LL, "the watchdog is told twice in its time");
	char pid[32];
	snprintf(pid, sizeof(pid), "%d", (int)getpid() + 1);
	setenv("WATCHDOG_PID", pid, 1);
	check(watchdog_period() == 0, "not a watchdog meant for another process");
	snprintf(pid, sizeof(pid), "%d", (int)getpid());
	setenv("WATCHDOG_PID", pid, 1);
	check(watchdog_period() == 5000000000LL, "but one meant for this one");
}

static void report(int fd, int type, int code, int value) {
	struct input_event ev[2] = {{.type = (unsigned short)type,
	                             .code = (unsigned short)code,
	                             .value = value},
	                            {.type = EV_SYN, .code = SYN_REPORT}};
	if (write(fd, ev, sizeof(ev)) != sizeof(ev)) {
		perror("write");
	}
}

static void down(int fd, bool on) {
	unsigned long bit = 1UL << (BTN_LEFT % (8 * sizeof(long)));
	if (on) {
		keys_now[fd][BTN_LEFT / (8 * sizeof(long))] |= bit;
	} else {
		keys_now[fd][BTN_LEFT / (8 * sizeof(long))] &= ~bit;
	}
}

// A mouse: the source reads one end of a pipe, the test writes the other
static int mouse(int *to) {
	int p[2];
	if (pipe2(p, O_NONBLOCK)) {
		return -1;
	}
	struct source *s = &sources[nsources++];
	memset(s, 0, sizeof(*s));
	s->fd = p[0];
	s->grabbed = true;
	*to = p[1];
	return p[0];
}

int main(void) {
	int p[2];
	if (pipe2(p, O_NONBLOCK)) {
		return 1;
	}
	out = p[0];
	uifd = p[1];
	int a, b;

	mouse(&a);
	report(a, EV_KEY, BTN_LEFT, 1);
	read_source(&sources[0]);
	check(!strcmp(sent(), "1"), "a press goes through");
	close(a); // unplugged
	read_source(&sources[0]);
	check(!strcmp(sent(), "0") && nsources == 0, "a mouse unplugged lets go of its button");

	int fa = mouse(&a);
	report(a, EV_KEY, BTN_LEFT, 1);
	read_source(&sources[0]);
	sent();
	down(fa, false); // released while the kernel dropped events
	report(a, EV_SYN, SYN_DROPPED, 0);
	read_source(&sources[0]);
	check(!strcmp(sent(), "0"), "a release lost in SYN_DROPPED is made up for");
	nsources = 0;

	mouse(&a);
	mouse(&b);
	report(a, EV_KEY, BTN_LEFT, 1);
	read_source(&sources[0]);
	report(b, EV_KEY, BTN_LEFT, 1);
	read_source(&sources[1]);
	report(a, EV_KEY, BTN_LEFT, 0);
	read_source(&sources[0]);
	check(!strcmp(sent(), "1"), "a button two mice hold stays down when one lets go");
	report(b, EV_KEY, BTN_LEFT, 0);
	read_source(&sources[1]);
	check(!strcmp(sent(), "0"), "and is released with the other");

	// A mouse taken while its button is down: the session saw the press, so it
	// must see the release too, before the mouse is grabbed
	nsources = 0;
	int q[2];
	if (pipe2(q, O_NONBLOCK)) {
		return 1;
	}
	down(q[0], true);
	take(q[0], "test", "test mouse");
	check(!grabbed[q[0]], "a mouse with a button down is not grabbed yet");
	report(q[1], EV_REL, REL_X, 5);
	read_source(&sources[0]);
	check(!grabbed[q[0]] && !strcmp(sent(), ""), "nor passed on while it is the session's");
	down(q[0], false);
	report(q[1], EV_KEY, BTN_LEFT, 0);
	read_source(&sources[0]);
	check(grabbed[q[0]] && !strcmp(sent(), ""), "it is grabbed once the button is let go");

	// A mouse whose node also has keys (a composite device): they are grabbed
	// with it, so the virtual device has to have them and pass them on
	nsources = 0;
	create_virtual();
	check(declared[KEY_VOLUMEUP] && declared[KEY_PLAYPAUSE] && declared[KEY_A] &&
	          declared[KEY_BRIGHTNESS_CYCLE] && declared[BTN_LEFT] && declared[BTN_TASK],
	      "the virtual device has the multimedia and keyboard keys");
	check(!declared[BTN_TOUCH] && !declared[BTN_TOOL_PEN] && !declared[BTN_TRIGGER] &&
	          !declared[BTN_SOUTH] && !declared[BTN_DPAD_UP] && !declared[BTN_TRIGGER_HAPPY1],
	      "and nothing that would make it a tablet or a joystick");

	mouse(&a);
	report(a, EV_KEY, KEY_VOLUMEUP, 1);
	read_source(&sources[0]);
	report(a, EV_KEY, KEY_VOLUMEUP, 2);
	read_source(&sources[0]);
	report(a, EV_KEY, KEY_VOLUMEUP, 0);
	read_source(&sources[0]);
	check(sent_is("%d:1 %d:2 %d:0 ", KEY_VOLUMEUP), "a key goes through, with its repeats");

	report(a, EV_KEY, KEY_PLAYPAUSE, 1);
	read_source(&sources[0]);
	sent_keys();
	close(a); // unplugged
	read_source(&sources[0]);
	check(sent_is("%d:0 ", KEY_PLAYPAUSE) && nsources == 0, "a mouse unplugged lets go of its key");

	fa = mouse(&a);
	report(a, EV_KEY, KEY_MUTE, 1);
	read_source(&sources[0]);
	sent_keys();
	key_down(fa, KEY_MUTE, false);
	report(a, EV_SYN, SYN_DROPPED, 0);
	read_source(&sources[0]);
	check(sent_is("%d:0 ", KEY_MUTE), "a key release lost in SYN_DROPPED is made up for");

	// A key pressed while the pointer is on its way does not make it jump there
	hand_x = drawn_x = 0;
	report(a, EV_REL, REL_X, 40);
	read_source(&sources[0]);
	report(a, EV_KEY, KEY_MUTE, 1);
	read_source(&sources[0]);
	check(drawn_x < hand_x, "a key leaves the pointer on its path");

	nsources = 0;
	int k[2];
	if (pipe2(k, O_NONBLOCK)) {
		return 1;
	}
	key_down(k[0], KEY_ENTER, true);
	take(k[0], "test", "test keys");
	check(!grabbed[k[0]], "a mouse with a key down is not grabbed yet");
	key_down(k[0], KEY_ENTER, false);
	report(k[1], EV_KEY, KEY_ENTER, 0);
	read_source(&sources[0]);
	check(grabbed[k[0]], "it is grabbed once the key is let go");

	check_service_manager();

	return fails != 0;
}
