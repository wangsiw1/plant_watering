#include "BluetoothWorker.h"

#include "BluetoothCrypto.h"
#include "BluetoothTransport.h"
#include "Utility.h"
#include "Valve.h"
#include "WorkerCommands.h"
#include "WorkerOtaService.h"
#include "WorkerReports.h"

#include <cstring>
#include <esp_mac.h>

namespace {
uint8_t gThisMac[6];

void parseAdvert(const uint8_t* data, size_t len, const NimBLEAdvertisedDevice* adv) {
  if (valveIsShuttingDown() || len < 6 || memcmp(data, gThisMac, 6) != 0) return;
  uint8_t targetMac[6];
  BtMessageId messageId{};
  uint8_t body[BT_TLV::MAX_BODY_SIZE];
  size_t bodyLen = 0;
  if (!BT_TLV::decodePacket(data, len, targetMac, messageId, body, bodyLen) ||
      !messageId.sessionId || !messageId.sequence) return;

  uint8_t sourceMac[6];
  BtTransport::getSourceMac(adv, sourceMac);
  if (body[0] == BT_TLV::TYPE_ACK && bodyLen == 1) {
    uint8_t pairedMac[6];
    if (WorkerCommands::copyPairedController(pairedMac) && memcmp(sourceMac, pairedMac, 6) != 0) {
      return;
    }
    BtTransport::markAck(sourceMac, messageId);
    return;
  }
  WorkerCommands::receive(sourceMac, messageId, body, bodyLen);
}
}  // namespace

bool mainMacIsSet() {
  uint8_t mac[6];
  return WorkerCommands::copyPairedController(mac);
}

void btWorkerExpirePairing() {
  WorkerCommands::expireIdlePairing();
}

void btWorkerAdvertiseStatus() {
  uint8_t target[6];
  bool paired = WorkerCommands::copyPairedController(target);
  WorkerReports::advertiseStatus(paired ? target : BT_TLV::BROADCAST_MAC);
}

void btWorkerBegin() {
  esp_read_mac(gThisMac, ESP_MAC_BT);
  char self[13];
  macToHexLower(gThisMac, self);
  uint8_t pairedMac[6];
  bool paired = WorkerCommands::restorePairing(pairedMac);
  char pairedText[13];
  macToHexLower(paired ? pairedMac : BT_TLV::BROADCAST_MAC, pairedText);
  LOG("BT worker init start mac=%s paired=%u paired_main=%s",
      self, paired ? 1u : 0u, pairedText);
  NimBLEDevice::init("plant-worker");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);

  if (!btCryptoInit()) {
    LOG("BT worker init failed reason=crypto");
    return;
  }
  if (!BtTransport::initSender()) {
    LOG("BT worker init failed reason=sender");
    return;
  }
  workerOtaServiceBegin();
  if (!WorkerCommands::begin()) return;

  BtTransport::setAdvertHandler(parseAdvert);
  BtTransport::installScanCallbacks();
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setInterval(150);
  scan->setWindow(50);
  scan->setMaxResults(0);
  if (BtTransport::startScan()) LOG("BT worker scan started interval=150 window=50");
}
