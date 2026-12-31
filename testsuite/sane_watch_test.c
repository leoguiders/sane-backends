#include "../include/sane/config.h"

#include <assert.h>
#include <string.h>
#ifdef __linux__
#include <dirent.h>
#include <sys/types.h>
#endif

#ifdef HAVE_LIBUDEV
#include <libudev.h>
#endif

#include "../include/sane/sane.h"

static SANE_Word cb_events;
static int cb_calls;
static void *cb_user_data;

static void
event_cb (SANE_Word events, void *user_data)
{
  cb_events |= events;
  cb_user_data = user_data;
  ++cb_calls;
}

#ifdef HAVE_LIBUDEV
struct fake_uevent
{
  const char *action;
  const char *matched;
};

static const struct fake_uevent *fake_events;
static size_t fake_event_count;
static size_t fake_event_index;
static int fake_device_unrefs;
static char fake_device_storage;

static void
fake_queue_set (const struct fake_uevent *events, size_t count)
{
  fake_events = events;
  fake_event_count = count;
  fake_event_index = 0;
  fake_device_unrefs = 0;
}

struct udev_device *
udev_monitor_receive_device (struct udev_monitor *monitor)
{
  (void) monitor;
  if (fake_event_index >= fake_event_count)
    return NULL;
  return (struct udev_device *) &fake_device_storage;
}

const char *
udev_device_get_action (struct udev_device *device)
{
  (void) device;
  if (fake_event_index >= fake_event_count)
    return NULL;
  return fake_events[fake_event_index].action;
}

const char *
udev_device_get_property_value (struct udev_device *device, const char *key)
{
  (void) device;
  if (fake_event_index >= fake_event_count
      || strcmp (key, "libsane_matched") != 0)
    return NULL;
  return fake_events[fake_event_index].matched;
}

struct udev_device *
udev_device_unref (struct udev_device *device)
{
  (void) device;
  if (fake_event_index < fake_event_count)
    ++fake_event_index;
  ++fake_device_unrefs;
  return NULL;
}

static void
pump_expect_change (void *user_data)
{
  static const struct fake_uevent events[] = {
    {"add", "yes"},
    {"remove", "yes"},
    {"change", "yes"},
    {"online", "yes"},
    {"add", "no"}
  };
  size_t event_count = sizeof (events) / sizeof (events[0]);

  fake_queue_set (events, event_count);
  cb_events = 0;
  cb_calls = 0;
  cb_user_data = NULL;
  assert (sane_watch_process_events () == SANE_STATUS_GOOD);
  assert (cb_calls == 1);
  assert (cb_events == SANE_EVENT_DEVICE_LIST_CHANGED);
  assert (cb_user_data == user_data);
  assert (fake_event_index == event_count);
  assert (fake_device_unrefs == (int) event_count);

  cb_events = 0;
  cb_calls = 0;
  cb_user_data = NULL;
  assert (sane_watch_process_events () == SANE_STATUS_GOOD);
  assert (cb_calls == 0);
}

static void
pump_expect_silence (void)
{
  static const struct fake_uevent events[] = {
    {"add", "no"},
    {"remove", "no"},
    {"change", "yes"},
    {"online", "yes"},
    {"remove", NULL},
    {"remove", "YES"},
    {NULL, "yes"},
    {"add", NULL}
  };
  size_t event_count = sizeof (events) / sizeof (events[0]);

  fake_queue_set (events, event_count);
  cb_events = 0;
  cb_calls = 0;
  cb_user_data = NULL;
  assert (sane_watch_process_events () == SANE_STATUS_GOOD);
  assert (cb_calls == 0);
  assert (fake_event_index == event_count);
  assert (fake_device_unrefs == (int) event_count);
}
#endif

#ifdef __linux__
static int
count_fds (void)
{
  DIR *dir;
  struct dirent *entry;
  int count = 0;

  dir = opendir ("/proc/self/fd");
  if (!dir)
    return -1;
  while ((entry = readdir (dir)) != NULL)
    if (strcmp (entry->d_name, ".") != 0
	&& strcmp (entry->d_name, "..") != 0)
      ++count;
  closedir (dir);
  return count;
}
#endif

/* one init, watch and exit cycle; runs green with and without udev */
static void
watch_cycle (void)
{
  SANE_Int fd = -1;

#ifdef HAVE_LIBUDEV
  SANE_Int fd2 = -1;
  int marker;

  assert (sane_watch_init (event_cb, &marker) == SANE_STATUS_GOOD);
  assert (sane_watch_get_fd (&fd) == SANE_STATUS_GOOD);
  assert (fd >= 0);

  /* repeated calls return the same fd */
  assert (sane_watch_get_fd (&fd2) == SANE_STATUS_GOOD);
  assert (fd2 == fd);

  /* the pump calls nothing back on an empty queue */
  cb_calls = 0;
  assert (sane_watch_process_events () == SANE_STATUS_GOOD);
  assert (cb_calls == 0);

  pump_expect_change (&marker);
  pump_expect_silence ();

  assert (sane_watch_exit () == SANE_STATUS_GOOD);
  assert (sane_watch_exit () == SANE_STATUS_INVAL);
  assert (sane_watch_get_fd (&fd) == SANE_STATUS_INVAL);
  assert (sane_watch_process_events () == SANE_STATUS_INVAL);
#else
  assert (sane_watch_init (event_cb, NULL) == SANE_STATUS_UNSUPPORTED);
  assert (sane_watch_get_fd (&fd) == SANE_STATUS_UNSUPPORTED);
  assert (sane_watch_exit () == SANE_STATUS_UNSUPPORTED);
  assert (sane_watch_process_events () == SANE_STATUS_UNSUPPORTED);
#endif
}

#ifdef HAVE_LIBUDEV
static void
test_double_watch (void)
{
  SANE_Int fd = -1;
  SANE_Int fd2 = -1;

  assert (sane_watch_init (event_cb, &fd) == SANE_STATUS_GOOD);
  assert (sane_watch_get_fd (&fd) == SANE_STATUS_GOOD);
  assert (fd >= 0);

  /* a second init is refused and the fd stays the same */
  assert (sane_watch_init (event_cb, &fd2) == SANE_STATUS_INVAL);
  assert (sane_watch_get_fd (&fd2) == SANE_STATUS_GOOD);
  assert (fd2 == fd);

  /* exit then a successful re-init starts a new watch */
  assert (sane_watch_exit () == SANE_STATUS_GOOD);
  fd2 = -1;
  assert (sane_watch_init (event_cb, &fd2) == SANE_STATUS_GOOD);
  assert (sane_watch_get_fd (&fd2) == SANE_STATUS_GOOD);
  assert (fd2 >= 0);

  assert (sane_watch_exit () == SANE_STATUS_GOOD);
}
#endif

int
main (void)
{
  SANE_Int version;
  SANE_Int fd = -1;
#ifdef __linux__
  int fds_before;
#endif
#ifdef HAVE_LIBUDEV
  int marker;
#endif
  int cycle;

  /* the watch is self-contained and needs no sane_init */
#ifdef HAVE_LIBUDEV
  assert (sane_watch_init (NULL, NULL) == SANE_STATUS_INVAL);
  assert (sane_watch_get_fd (&fd) == SANE_STATUS_INVAL);
  assert (sane_watch_exit () == SANE_STATUS_INVAL);
  assert (sane_watch_process_events () == SANE_STATUS_INVAL);
#else
  assert (sane_watch_init (NULL, NULL) == SANE_STATUS_UNSUPPORTED);
  assert (sane_watch_get_fd (&fd) == SANE_STATUS_UNSUPPORTED);
  assert (sane_watch_exit () == SANE_STATUS_UNSUPPORTED);
  assert (sane_watch_process_events () == SANE_STATUS_UNSUPPORTED);
#endif

#ifdef HAVE_LIBUDEV
  assert (sane_watch_init (event_cb, &marker) == SANE_STATUS_GOOD);
  assert (sane_watch_get_fd (&fd) == SANE_STATUS_GOOD);
  assert (fd >= 0);

  /* the pump calls nothing back on an empty queue */
  cb_calls = 0;
  assert (sane_watch_process_events () == SANE_STATUS_GOOD);
  assert (cb_calls == 0);

  pump_expect_change (&marker);
  pump_expect_silence ();

  assert (sane_watch_exit () == SANE_STATUS_GOOD);
  assert (sane_watch_get_fd (&fd) == SANE_STATUS_INVAL);

  test_double_watch ();
#else
  assert (sane_watch_init (event_cb, NULL) == SANE_STATUS_UNSUPPORTED);
  assert (sane_watch_get_fd (&fd) == SANE_STATUS_UNSUPPORTED);
  assert (sane_watch_exit () == SANE_STATUS_UNSUPPORTED);
  assert (sane_watch_process_events () == SANE_STATUS_UNSUPPORTED);
#endif

#ifdef __linux__
  fds_before = count_fds ();
#endif

  for (cycle = 0; cycle < 3; ++cycle)
    {
      assert (sane_init (&version, NULL) == SANE_STATUS_GOOD);

      /* a NULL callback is rejected */
#ifdef HAVE_LIBUDEV
      assert (sane_watch_init (NULL, NULL) == SANE_STATUS_INVAL);
#else
      assert (sane_watch_init (NULL, NULL) == SANE_STATUS_UNSUPPORTED);
#endif

      watch_cycle ();

      /* sane_exit does not stop an active watch */
#ifdef HAVE_LIBUDEV
      assert (sane_watch_init (event_cb, NULL) == SANE_STATUS_GOOD);
#endif
      sane_exit ();
#ifdef HAVE_LIBUDEV
      assert (sane_watch_get_fd (&fd) == SANE_STATUS_GOOD);
      assert (sane_watch_exit () == SANE_STATUS_GOOD);
      assert (sane_watch_get_fd (&fd) == SANE_STATUS_INVAL);
      assert (sane_watch_process_events () == SANE_STATUS_INVAL);
#else
      assert (sane_watch_get_fd (&fd) == SANE_STATUS_UNSUPPORTED);
      assert (sane_watch_exit () == SANE_STATUS_UNSUPPORTED);
      assert (sane_watch_process_events () == SANE_STATUS_UNSUPPORTED);
#endif
    }

#ifdef __linux__
  /* skip the fd accounting if /proc is not available */
  if (fds_before >= 0)
    assert (count_fds () == fds_before);
#endif

  return 0;
}
