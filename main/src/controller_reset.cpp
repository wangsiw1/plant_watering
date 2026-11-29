#include "ControllerReset.h"

#include "AutoRecovery.h"
#include "ClockManager.h"
#include "Pump.h"
#include "SettingsStorage.h"

bool clearAllSettings() {
  if (getAutoEnabled() && !setAutoEnabled(false)) return false;
  stopPump();
  if (!resetStoredSettings()) return false;
  autoRecoverySetArmed(false);
  clockResetToDefault();
  saveSettingsNow();
  return true;
}
