#include "system/camerad/cameras/camera_common.h"

#include <cassert>

#include "common/params.h"
#include "common/util.h"
#include "common/swaglog.h"

int main(int argc, char *argv[]) {
  // doesn't need RT priority since we're using isolcpus
  int ret = util::set_core_affinity({6});
  assert(ret == 0 || Params().getBool("IsOffroad")); // failure ok while offroad due to offlining cores

  // FM Pilot: core 6 isn't camerad's alone here. plannerd / radard run on it at FIFO 51 (upstream) and on a Rivian
  // controlsd too at FIFO 53 (8dcc602ff, so it keeps 100 Hz), and they preempt a non-RT camerad. When camerad is late
  // queueing the next request, the ISP reports a bubble: "camera 1 IFE sync failed after 60 ms", camerad flushes and
  // requeues both road cameras (~270 ms without frames) and modeldLagging follows for ~9 s (Dec 18-19 drives 0000019c,
  // 000001a8, 000001ac, 000001ae). FIFO 54 puts camerad above all three on its core, as camerad ran before isolcpus
  // (realtime.py's notes: camerad = 54). Its work is short per frame; failure is non-fatal.
  if (util::set_realtime_priority(54) != 0) {
    LOGW("camerad: could not set realtime priority");
  }

  camerad_thread();
  return 0;
}
