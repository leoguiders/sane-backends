/* Exercise init, device enumeration and exit for every libusb backend. */
#include <dirent.h>
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sane/sane.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#define CYCLES 1

enum
{
  BACKEND_FAILED = 1,
  BACKEND_INIT_UNAVAILABLE = 2
};

/* Keep synchronized with backends using sanei_usb_init(); several helpers
   have a different name from their loadable backend module. */
static const char *const backends[] = {
  "artec_eplus48u", "avision", "canon630u", "canon_dr", "canon_lide70",
  "cardscan", "coolscan2", "coolscan3", "epjitsu", "epson", "epson2",
  "epsonds", "fujitsu", "genesys", "gt68xx", "hp", "hp3500", "hp3900",
  "hp4200", "hp5400", "hp5590", "hpljm1005", "kodakaio", "kvs1025",
  "kvs20xx", "kvs40xx", "lexmark", "lexmark_x2600", "ma1509", "magicolor",
  "mustek_usb", "mustek_usb2", "niash", "pieusb", "pixma", "plustek",
  "ricoh2", "rts8891", "sm3600", "sm3840", "snapscan", "sp1130n", "stv680",
  "u12", "umax", "umax1220u", "xerox_mfp"
};

typedef SANE_Status (*sane_init_fn)(SANE_Int *, SANE_Auth_Callback);
typedef void (*sane_exit_fn)(void);
typedef SANE_Status (*sane_get_devices_fn)(const SANE_Device ***,
                                           SANE_Bool);

/* /proc/self/fd is available on Linux. Return -1 where it is unavailable. */
static int
count_open_fds(void)
{
  DIR *dir = opendir("/proc/self/fd");
  struct dirent *entry;
  int count = 0;

  if (!dir)
    return -1;
  while ((entry = readdir(dir)) != NULL)
    if (strcmp(entry->d_name, ".") && strcmp(entry->d_name, ".."))
      ++count;
  closedir(dir);
  return count;
}

static int
exercise_backend_in_child(const char *name)
{
  char path[256];
  void *module;
  sane_init_fn init;
  sane_exit_fn exit_backend;
  sane_get_devices_fn get_devices;
  int baseline;
  int cycle;

  if (snprintf(path, sizeof(path), "../backend/.libs/libsane-%s.so", name)
      >= (int) sizeof(path))
    return 1;
  module = dlopen(path, RTLD_NOW | RTLD_LOCAL);
  if (!module)
    {
      fprintf(stderr, "%s: dlopen failed: %s\n", name, dlerror());
      return 1;
    }

  *(void **) (&init) = dlsym(module, "sane_init");
  *(void **) (&exit_backend) = dlsym(module, "sane_exit");
  *(void **) (&get_devices) = dlsym(module, "sane_get_devices");
  if (!init || !exit_backend || !get_devices)
    {
      fprintf(stderr, "%s: required SANE entry point is missing\n", name);
      dlclose(module);
      return 1;
    }

  baseline = count_open_fds();
  for (cycle = 0; cycle < CYCLES; ++cycle)
    {
      SANE_Int version = 0;
      const SANE_Device **devices = NULL;
      SANE_Status status = init(&version, NULL);

      if (status != SANE_STATUS_GOOD)
        {
          /* A headless build runner may lack a backend's config file, device,
             or required access. Still exercise sane_exit after partial init. */
          exit_backend();
          if (baseline >= 0)
            {
              int current = count_open_fds();
              if (current != baseline)
                {
                  fprintf(stderr, "%s: fd count changed after failed init "
                          "(status %d, %d -> %d)\n", name, status, baseline,
                          current);
                  dlclose(module);
                  return BACKEND_FAILED;
                }
            }
          fprintf(stderr, "%s: init unavailable (status %d); cleanup passed\n",
                  name, status);
          dlclose(module);
          return BACKEND_INIT_UNAVAILABLE;
        }
      status = get_devices(&devices, SANE_FALSE);
      exit_backend();
      if (status != SANE_STATUS_GOOD)
        {
          fprintf(stderr, "%s: sane_get_devices cycle %d returned status %d\n",
                  name, cycle + 1, status);
          dlclose(module);
          return 1;
        }
      if (baseline >= 0)
        {
          int current = count_open_fds();
          if (current != baseline)
            {
              fprintf(stderr, "%s: file descriptor count changed after cycle %d "
                      "(%d -> %d)\n", name, cycle + 1, baseline, current);
              dlclose(module);
              return 1;
            }
        }
    }

  dlclose(module);
  printf("%s: init/enumerate/exit passed\n", name);
  return 0;
}

/* A backend may have process-global state or abort during cleanup. Isolate it
   so every backend is still exercised and failures are attributed correctly. */
static int
exercise_backend(const char *name)
{
  pid_t child = fork();
  int status;

  if (child < 0)
    {
      perror("fork");
      return 1;
    }
  if (child == 0)
    {
      int result = exercise_backend_in_child(name);
      fflush(NULL);
      _exit(result);
    }
  if (waitpid(child, &status, 0) < 0)
    {
      perror("waitpid");
      return 1;
    }
  if (!WIFEXITED(status)
      || (WEXITSTATUS(status) != EXIT_SUCCESS
          && WEXITSTATUS(status) != BACKEND_INIT_UNAVAILABLE))
    {
      if (WIFSIGNALED(status))
        fprintf(stderr, "%s: terminated by signal %d\n", name,
                WTERMSIG(status));
      return 1;
    }
  return WEXITSTATUS(status);
}

int
main(void)
{
  size_t i;
  int failures = 0;
  int unavailable = 0;

  for (i = 0; i < sizeof(backends) / sizeof(backends[0]); ++i)
    {
      int result = exercise_backend(backends[i]);
      failures += result == BACKEND_FAILED;
      unavailable += result == BACKEND_INIT_UNAVAILABLE;
    }
  printf("USB backend lifecycle: %lu backends, %d init unavailable "
         "(cleanup checked), %d failures\n",
         (unsigned long) (sizeof(backends) / sizeof(backends[0])), unavailable,
         failures);
  return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
