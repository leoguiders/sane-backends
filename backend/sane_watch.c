/** @file sane_watch.c
 * Support for watching device events.
 */

#include "../include/sane/config.h"

#include <fcntl.h>
#include <string.h>

#ifdef HAVE_LIBUDEV
#include <libudev.h>
#endif

#define BACKEND_NAME sane_watch

#include "../include/sane/sane.h"
#include "../include/sane/sanei.h"
#ifdef HAVE_LIBUDEV
#include "../include/sane/sanei_debug.h"
#endif

#define WATCH_MONITOR_RCVBUF (128 * 1024)

#ifdef HAVE_LIBUDEV

static SANE_Device_Event_Callback watch_callback;
static void *watch_user_data;
static struct udev *watch_udev;
static struct udev_monitor *watch_monitor;

static SANE_Status
watch_monitor_new (void)
{
  struct udev_monitor *monitor = NULL;
  int monitor_fd;

  if (!watch_udev)
    {
      watch_udev = udev_new ();
      if (!watch_udev)
	{
	  DBG (1, "watch_monitor_new: udev_new failed\n");
	  return SANE_STATUS_NO_MEM;
	}
    }

  monitor = udev_monitor_new_from_netlink (watch_udev, "udev");
  if (!monitor)
    {
      DBG (1, "watch_monitor_new: udev_monitor_new_from_netlink failed\n");
      goto error;
    }

  if (udev_monitor_filter_add_match_subsystem_devtype
      (monitor, "usb", "usb_device") < 0)
    {
      DBG (1, "watch_monitor_new: subsystem filter for `usb' failed\n");
      goto error;
    }
  if (udev_monitor_filter_add_match_subsystem_devtype
      (monitor, "scsi_generic", NULL) < 0)
    {
      DBG (1, "watch_monitor_new: subsystem filter for `scsi_generic' failed\n");
      goto error;
    }

  if (udev_monitor_set_receive_buffer_size (monitor, WATCH_MONITOR_RCVBUF) < 0)
    {
      DBG (1, "watch_monitor_new: udev_monitor_set_receive_buffer_size failed\n");
      goto error;
    }

  if (udev_monitor_enable_receiving (monitor) < 0)
    {
      DBG (1, "watch_monitor_new: udev_monitor_enable_receiving failed\n");
      goto error;
    }

  monitor_fd = udev_monitor_get_fd (monitor);
  if (monitor_fd < 0)
    {
      DBG (1, "watch_monitor_new: udev_monitor_get_fd failed\n");
      goto error;
    }
  if (fcntl (monitor_fd, F_SETFL,
	     fcntl (monitor_fd, F_GETFL) | O_NONBLOCK) < 0)
    {
      DBG (1, "watch_monitor_new: setting a non-blocking fd failed\n");
      goto error;
    }

  watch_monitor = monitor;
  return SANE_STATUS_GOOD;

error:
  if (monitor)
    udev_monitor_unref (monitor);
  if (watch_udev)
    {
      udev_unref (watch_udev);
      watch_udev = NULL;
    }
  return SANE_STATUS_IO_ERROR;
}

static SANE_Word
watch_process_uevent (const char *action, const char *libsane_matched)
{
  if (!action || !libsane_matched)
    return 0;
  if (strcmp (action, "add") != 0 && strcmp (action, "remove") != 0)
    return 0;

  if (strcmp (libsane_matched, "yes") != 0)
    return 0;

  return SANE_EVENT_DEVICE_LIST_CHANGED;
}

SANE_Status
sane_watch_init (SANE_Device_Event_Callback notify, void *user_data)
{
  SANE_Status status;

  DBG_INIT ();

  DBG (3, "sane_watch_init\n");

  if (!notify)
    return SANE_STATUS_INVAL;

  if (watch_monitor)
    return SANE_STATUS_INVAL;

  status = watch_monitor_new ();
  if (status != SANE_STATUS_GOOD)
    return status;

  watch_callback = notify;
  watch_user_data = user_data;

  return SANE_STATUS_GOOD;
}

SANE_Status
sane_watch_get_fd (SANE_Int * fd)
{
  DBG (3, "sane_watch_get_fd(fdp=%p)\n", (void *) fd);

  if (!watch_monitor || !fd)
    return SANE_STATUS_INVAL;

  *fd = udev_monitor_get_fd (watch_monitor);

  return SANE_STATUS_GOOD;
}

SANE_Status
sane_watch_exit (void)
{
  DBG (3, "sane_watch_exit\n");

  if (!watch_monitor)
    return SANE_STATUS_INVAL;

  udev_monitor_unref (watch_monitor);
  watch_monitor = NULL;

  if (watch_udev)
    {
      udev_unref (watch_udev);
      watch_udev = NULL;
    }

  watch_callback = NULL;
  watch_user_data = NULL;

  return SANE_STATUS_GOOD;
}

SANE_Status
sane_watch_process_events (void)
{
  SANE_Word events = 0;
  struct udev_device *device;

  DBG (3, "sane_watch_process_events\n");

  if (!watch_monitor)
    return SANE_STATUS_INVAL;

  while (watch_monitor
	 && (device = udev_monitor_receive_device (watch_monitor)) != NULL)
    {
      const char *action = udev_device_get_action (device);
      const char *matched = udev_device_get_property_value (device,
							    "libsane_matched");

      events |= watch_process_uevent (action, matched);
      udev_device_unref (device);
    }

  if (events && watch_callback)
    watch_callback (events, watch_user_data);

  return SANE_STATUS_GOOD;
}

#else /* !HAVE_LIBUDEV */

SANE_Status
sane_watch_init (SANE_Device_Event_Callback notify, void *user_data)
{
  (void) notify;
  (void) user_data;
  return SANE_STATUS_UNSUPPORTED;
}

SANE_Status
sane_watch_get_fd (SANE_Int * fd)
{
  (void) fd;
  return SANE_STATUS_UNSUPPORTED;
}

SANE_Status
sane_watch_exit (void)
{
  return SANE_STATUS_UNSUPPORTED;
}

SANE_Status
sane_watch_process_events (void)
{
  return SANE_STATUS_UNSUPPORTED;
}

#endif /* !HAVE_LIBUDEV */
