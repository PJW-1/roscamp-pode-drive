// 이벤트 스레드(dds.ev.*)가 잠금을 잡기 직전에 가끔 늦어지게 한다. DDS 코드는 그대로다.
#define _GNU_SOURCE
#include <dlfcn.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <sys/prctl.h>
#include <time.h>
static int (*real)(pthread_mutex_t*); static int us = -1, one_in = 10;
static __thread int kind, seen; static __thread unsigned seed;
int pthread_mutex_lock(pthread_mutex_t* m) {
  if (!real) real = dlsym(RTLD_NEXT, "pthread_mutex_lock");
  if (us < 0) { const char* e = getenv("EV_US"); us = e ? atoi(e) : 0; e = getenv("EV_ONE_IN"); if (e) one_in = atoi(e); }
  if (us && !kind && seen < 5000) { char n[17] = {0}; ++seen; prctl(PR_GET_NAME, n, 0, 0, 0); if (!strncmp(n, "dds.ev", 6)) { kind = 1; seed = (unsigned)(size_t)&seed; } }
  if (kind && rand_r(&seed) % one_in == 0) { struct timespec t = {0, us * 1000L}; nanosleep(&t, 0); }
  return real(m);
}
