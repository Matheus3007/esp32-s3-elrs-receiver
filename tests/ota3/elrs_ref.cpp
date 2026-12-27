// The transmitter side: ExpressLRS 3.5.5's own files, unchanged, compiled as its transmitter. Only their hardware headers are replaced (stub/).
#include "OTA.h"
#include "common.h"
#include "FHSS.h"
#include "stubborn_receiver.h"
#include "stubborn_sender.h"
#include <string.h>
options_t firmwareOptions; uint8_t UID[6]; static mod_t mod; mod_t *ExpressLRS_currAirRate_Modparams = &mod; CRSF::ls_t CRSF::LinkStatistics;
static uint8_t tlm_buf[64], msp_buf[64]; static StubbornReceiver tlm; static StubbornSender msp;
extern "C" {
void ref_start(const uint8_t uid[6], int hybrid, int hop) {
    memcpy(UID, uid, 6); mod.FHSShopInterval = (uint8_t)hop; OtaUpdateCrcInitFromUid(); OtaUpdateSerializers(hybrid ? smHybridOr16ch : smWideOr8ch, OTA4_PACKET_SIZE);
    FHSSrandomiseFHSSsequence(((uint32_t)UID[2] << 24) + ((uint32_t)UID[3] << 16) + ((uint32_t)UID[4] << 8) + (UID[5] ^ OTA_VERSION_ID));       // uidMacSeedGet()
    tlm.setMaxPackageIndex(ELRS4_TELEMETRY_MAX_PACKAGES); tlm.ResetState(); tlm.SetDataToReceive(tlm_buf, sizeof tlm_buf);
    msp.setMaxPackageIndex(ELRS_MSP_MAX_PACKAGES); msp.ResetState();
}
const uint8_t *ref_hops(int *sync) { *sync = sync_channel; return FHSSsequence; }
void ref_rc(uint8_t nonce, const uint32_t *ch, int denom, uint8_t power, uint8_t p[8]) {
    OTA_Packet_s o; memset(&o, 0, sizeof o); OtaNonce = nonce; CRSF::LinkStatistics.uplink_TX_Power = power;
    OtaPackChannelData(&o, ch, tlm.GetCurrentConfirm(), (uint8_t)denom); OtaGeneratePacketCrc(&o); memcpy(p, &o, 8);
}
void ref_sync(uint8_t nonce, uint8_t index, int hybrid, int ratio, int rate, uint8_t model, uint8_t p[8]) {       // tx_main.cpp, GenerateSyncPacketData()
    OTA_Packet_s o; memset(&o, 0, sizeof o); OtaNonce = nonce; o.std.type = PACKET_TYPE_SYNC; o.std.sync.fhssIndex = index; o.std.sync.nonce = nonce; o.std.sync.rateIndex = (uint8_t)rate;
    o.std.sync.newTlmRatio = (uint8_t)ratio; o.std.sync.switchEncMode = (uint8_t)hybrid; o.std.sync.UID3 = UID[3]; o.std.sync.UID4 = UID[4]; o.std.sync.UID5 = UID[5];
    if (model != 255) o.std.sync.UID5 ^= (uint8_t)(~model) & MODELMATCH_MASK;
    OtaGeneratePacketCrc(&o); memcpy(p, &o, 8);
}
void ref_msp_put(uint8_t *data, int n) { memcpy(msp_buf, data, (size_t)n); msp.SetDataToTransmit(msp_buf, (uint8_t)n); }
int ref_msp_busy(void) { return msp.IsActive(); }
void ref_msp(uint8_t nonce, uint8_t p[8]) { OTA_Packet_s o; memset(&o, 0, sizeof o); OtaNonce = nonce; o.std.type = PACKET_TYPE_MSPDATA; o.std.msp_ul.packageIndex = msp.GetCurrentPayload(o.std.msp_ul.payload, sizeof o.std.msp_ul.payload); OtaGeneratePacketCrc(&o); memcpy(p, &o, 8); }
// tx_main.cpp, ProcessTLMpacket(). 0: refused, 1: link report, 2: data. stats: RSSI, LQ, SNR, model match
int ref_downlink(uint8_t nonce, const uint8_t p[8], int stats[4]) {
    OTA_Packet_s o; memset(&o, 0, sizeof o); memcpy(&o, p, 8); OtaNonce = nonce;
    if (!OtaValidatePacketCrc(&o) || o.std.type != PACKET_TYPE_TLM) return 0;
    if (o.std.tlm_dl.type == ELRS_TELEMETRY_TYPE_LINK) { const OTA_LinkStats_s &s = o.std.tlm_dl.ul_link_stats.stats; stats[0] = -s.uplink_RSSI_1; stats[1] = s.lq; stats[2] = s.SNR; stats[3] = s.modelMatch; msp.ConfirmCurrentPayload(s.mspConfirm); return 1; }
    if (o.std.tlm_dl.type != ELRS_TELEMETRY_TYPE_DATA) return 0;
    tlm.ReceiveData(o.std.tlm_dl.packageIndex & ELRS4_TELEMETRY_MAX_PACKAGES, o.std.tlm_dl.payload, sizeof o.std.tlm_dl.payload); return 2;
}
int ref_frame(uint8_t *to) { if (!tlm.HasFinishedData()) return 0; memcpy(to, tlm_buf, 64); tlm.Unlock(); return 1; }
}