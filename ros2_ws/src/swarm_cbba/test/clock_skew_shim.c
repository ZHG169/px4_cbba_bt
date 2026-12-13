// 測試用：讓一個程序的系統時鐘（CLOCK_REALTIME）偏 CLOCK_SKEW_S 秒（2026-12-13，時鐘偏差的節點測試 skew_iface.sh）。
// 模擬容器都共用主機的時鐘，做不出 chrony 沒對好的情況；libfaketime 不在映像裡，所以自己寫一個最小的 LD_PRELOAD。
// 只改 CLOCK_REALTIME（std::chrono::system_clock、ROS 的系統時間）；CLOCK_MONOTONIC（steady_clock、wall timer）不動。
// 編譯：gcc -shared -fPIC -O2 -o skew.so clock_skew_shim.c -ldl
// 用法：LD_PRELOAD=skew.so CLOCK_SKEW_S=-2.0 ros2 run swarm_cbba cbba_node …
#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdlib.h>
#include <sys/time.h>
#include <time.h>

static long long skew_ns(void)
{
  static int init = 0;
  static long long ns = 0;
  if (!init) {
    const char * v = getenv("CLOCK_SKEW_S");
    ns = v ? (long long)(atof(v) * 1e9) : 0;
    init = 1;
  }
  return ns;
}

static void shift(struct timespec * ts, long long ns)
{
  long long t = (long long)ts->tv_sec * 1000000000LL + ts->tv_nsec + ns;
  ts->tv_sec = (time_t)(t / 1000000000LL);
  ts->tv_nsec = (long)(t % 1000000000LL);
  if (ts->tv_nsec < 0) {
    ts->tv_nsec += 1000000000L;
    ts->tv_sec -= 1;
  }
}

int clock_gettime(clockid_t id, struct timespec * ts)
{
  static int (* real)(clockid_t, struct timespec *) = NULL;
  if (!real) {
    real = (int (*)(clockid_t, struct timespec *))dlsym(RTLD_NEXT, "clock_gettime");
  }
  const int r = real(id, ts);
  if (r == 0 && (id == CLOCK_REALTIME || id == CLOCK_REALTIME_COARSE)) {
    shift(ts, skew_ns());
  }
  return r;
}

int gettimeofday(struct timeval * tv, void * tz)
{
  struct timespec ts;
  const int r = clock_gettime(CLOCK_REALTIME, &ts);
  if (r == 0 && tv) {
    tv->tv_sec = ts.tv_sec;
    tv->tv_usec = ts.tv_nsec / 1000;
  }
  (void)tz;
  return r;
}

time_t time(time_t * out)
{
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  if (out) {
    *out = ts.tv_sec;
  }
  return ts.tv_sec;
}
