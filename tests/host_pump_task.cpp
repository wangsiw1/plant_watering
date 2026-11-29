#include "freertos/queue.h"
#include "freertos/task.h"

// Resume the production pump task until it blocks on its empty input queue.
static void (*pumpTask)(void*);
TickType_t hostPumpWait;
void hostRunPumpTask() {
  try {
    pumpTask(nullptr);
  } catch (HostTaskBlocked&) {}
}
int xTaskCreate(void (*task)(void*), const char*, unsigned, void*, unsigned, void*) {
  pumpTask = task;
  return pdPASS;
}
