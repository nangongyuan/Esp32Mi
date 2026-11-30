// See ble_presence.h. The device is a keyboard-only HOGP peripheral whose only purpose is to
// be reconnectable: iOS/Android keep a bond for a paired keyboard and re-establish the link
// themselves, in the background, without an app. That reconnect *is* the presence signal.
//
// Why the GATT table is copied from iPhoneAgent's ble_hid.cpp instead of writing something
// smaller: every one of those attributes is there for a reason learned the hard way -
//  * READ_ENC on the Report Reference (0x2908) is what makes iOS start pairing during its
//    discovery walk. Without it the phone shows "connected", never bonds, and everything
//    after that is a silent no-op.
//  * PnP ID (0x2A50) makes host stacks treat us as a real HID device, not a generic gadget.
//  * Two Report characteristics sharing UUID 0x2A4D are legal and required by the report map.
//
// What is added on top of that: multiple simultaneous links (3), re-arming advertising after
// each connect, a member slot table in NVS, and the pairing window.
#include "ble_presence.h"

#include <Arduino.h>
#include <stdio.h>
#include <string.h>

#include "../mijia/mijia.h"   // mijia_gap_event（C 链接）：米家 App 的 GATT 连接分流

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_hs_id.h"
#include "host/ble_hs_mbuf.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "store/config/ble_store_config.h"

#include <nvs.h>

#include "../config.h"
#include "../evt/evt.h"
#include "../net/status.h"
#include "nvs_bond_store.h"
#include "presence_sm.h"

// Not in any public header (bleprph declares it by hand too).
extern "C" void ble_store_config_init(void);

#define ADV_TEXT(s)                              \
  do {                                           \
    strncpy(g_st.pr_adv_state, (s), sizeof g_st.pr_adv_state - 1); \
    g_st.pr_adv_state[sizeof g_st.pr_adv_state - 1] = 0;           \
  } while (0)

// ---------------------------------------------------------------- member slots
// slot i <-> one phone's identity address. Written once at pairing, read on every connect, so
// it lives in NVS (namespace "prslot", keys "s0".."s2", 8 bytes each).
typedef struct {
  uint8_t used;
  uint8_t type;
  uint8_t addr[6];
} slot_t;

static slot_t s_slots[PRESENCE_MAX];
static bool s_slot_dirty;
static uint8_t s_slot_count;  // from PRESENCE_MEMBERS, filled by presence_sm_init()

static nvs_handle_t s_slot_nvs;
static bool s_slot_nvs_ok;

static const ble_addr_t *slot_addr(uint8_t slot) {
  static ble_addr_t a;
  if (slot >= PRESENCE_MAX || !s_slots[slot].used) return nullptr;
  a.type = s_slots[slot].type;
  memcpy(a.val, s_slots[slot].addr, 6);
  return &a;
}

static uint8_t slot_find(const ble_addr_t *a) {
  if (!a) return 0xFF;
  for (uint8_t i = 0; i < PRESENCE_MAX; i++) {
    if (!s_slots[i].used) continue;
    if (s_slots[i].type == a->type && !memcmp(s_slots[i].addr, a->val, 6)) return i;
  }
  return 0xFF;
}

static void slot_set(uint8_t slot, const ble_addr_t *a) {
  if (slot >= PRESENCE_MAX || !a) return;
  s_slots[slot].used = 1;
  s_slots[slot].type = a->type;
  memcpy(s_slots[slot].addr, a->val, 6);
  s_slot_dirty = true;
}

static void slot_clear(uint8_t slot) {
  if (slot >= PRESENCE_MAX) return;
  memset(&s_slots[slot], 0, sizeof s_slots[slot]);
  s_slot_dirty = true;
}

static uint8_t slot_claim(const ble_addr_t *a) {
  uint8_t found = slot_find(a);
  if (found != 0xFF) return found;
  for (uint8_t i = 0; i < s_slot_count && i < PRESENCE_MAX; i++) {
    if (s_slots[i].used) continue;
    slot_set(i, a);
    return i;
  }
  return 0xFF;  // every member slot is taken
}

static void slot_load(void) {
  memset(s_slots, 0, sizeof s_slots);
  if (nvs_open("prslot", NVS_READWRITE, &s_slot_nvs) != ESP_OK) return;
  s_slot_nvs_ok = true;
  for (uint8_t i = 0; i < PRESENCE_MAX; i++) {
    char key[4] = {'s', (char)('0' + i), 0, 0};
    uint8_t buf[8];
    size_t len = sizeof buf;
    if (nvs_get_blob(s_slot_nvs, key, buf, &len) != ESP_OK || len != sizeof buf || !buf[0]) continue;
    s_slots[i].used = 1;
    s_slots[i].type = buf[1];
    memcpy(s_slots[i].addr, buf + 2, 6);
  }
}

static void slot_save(void) {
  if (!s_slot_nvs_ok || !s_slot_dirty) return;
  s_slot_dirty = false;
  for (uint8_t i = 0; i < PRESENCE_MAX; i++) {
    char key[4] = {'s', (char)('0' + i), 0, 0};
    uint8_t buf[8] = {s_slots[i].used, s_slots[i].type, 0, 0, 0, 0, 0, 0};
    memcpy(buf + 2, s_slots[i].addr, 6);
    nvs_set_blob(s_slot_nvs, key, buf, sizeof buf);
  }
  nvs_commit(s_slot_nvs);
}

// ---------------------------------------------------------------- link table
// One entry per live link. slot = 0xFF until we know which member (or which stranger) it is.
typedef struct {
  uint16_t handle;
  uint8_t slot;
  bool bonded;
  bool sec_tried;        // we asked for encryption once
  bool foreign;          // not a presence member (mijia App session): held, counted separately
  uint32_t up_ms;        // when the link appeared
  uint32_t deadline_ms;  // 0 = no deadline; else terminate if still unbonded by then
} link_t;

static link_t s_links[PRESENCE_MAX];

static link_t *link_find(uint16_t handle) {
  for (uint8_t i = 0; i < PRESENCE_MAX; i++)
    if (s_links[i].handle == handle) return &s_links[i];
  return nullptr;
}

static link_t *link_alloc(uint16_t handle) {
  for (uint8_t i = 0; i < PRESENCE_MAX; i++) {
    if (s_links[i].handle == BLE_HS_CONN_HANDLE_NONE) {
      s_links[i] = {handle, 0xFF, false, false, false, millis(), 0};
      return &s_links[i];
    }
  }
  return nullptr;
}

static void link_free(uint16_t handle) {
  link_t *l = link_find(handle);
  if (l) *l = {BLE_HS_CONN_HANDLE_NONE, 0xFF, false, false, false, 0, 0};
}

// 只数"presence 自己"的链路：被认领的米家 App 会话不占成员配额，否则一台手机
// 上来做一次绑定就会让 adv 判定"槽满"，把第三个人挡在门外。
static int link_count(void) {
  int n = 0;
  for (uint8_t i = 0; i < PRESENCE_MAX; i++)
    if (s_links[i].handle != BLE_HS_CONN_HANDLE_NONE && !s_links[i].foreign) n++;
  return n;
}

static int link_count_all(void) {
  int n = 0;
  for (uint8_t i = 0; i < PRESENCE_MAX; i++)
    if (s_links[i].handle != BLE_HS_CONN_HANDLE_NONE) n++;
  return n;
}

// ---------------------------------------------------------------- module state
static bool s_started;
static bool s_synced;
static bool s_adv_on;      // mirrors ble_gap_adv_active(); diagnostic only
static bool s_radio_off;   // diagnostic: advertising held down so a bonded phone cannot return
static int8_t s_adv_rc = -1;
static uint32_t s_adv_ms;
static uint8_t s_addr_type;
static const char *s_name = PRESENCE_NAME;
static uint32_t s_pair_until;  // millis deadline, 0 = window closed

// The most recent peer, so `bind <slot>` can fix "paired in the wrong order".
static ble_addr_t s_last_addr;
static bool s_last_valid;

static bool window_open(void) { return s_pair_until != 0; }

// ---------------------------------------------------------------- own address
// A random *static* address, generated once and kept in NVS. Two reasons:
//  * a phone/PC that still holds a bond we no longer have keeps retrying the link and every
//    attempt dies at link establishment (measured: HCI 0x1A, ten times a minute). Rotating our
//    address on `forget` makes the peer treat us as a new device instead of looping forever;
//  * it is what every real HID accessory does anyway.
static uint8_t s_id_addr[6];
static bool s_id_addr_ok;

static void id_addr_make(void) {
  uint32_t a = esp_random(), b = esp_random();
  memcpy(s_id_addr, &a, 4);
  memcpy(s_id_addr + 4, &b, 2);
  s_id_addr[5] |= 0xC0;  // static random: the two top bits of the MS octet
}

static void id_addr_load(void) {
  nvs_handle_t h;
  if (nvs_open("prid", NVS_READWRITE, &h) != ESP_OK) {
    id_addr_make();  // still usable, just not stable across boots
    s_id_addr_ok = false;
    return;
  }
  size_t len = sizeof s_id_addr;
  if (nvs_get_blob(h, "addr", s_id_addr, &len) != ESP_OK || len != sizeof s_id_addr) {
    id_addr_make();
    nvs_set_blob(h, "addr", s_id_addr, sizeof s_id_addr);
    nvs_commit(h);
  }
  nvs_close(h);
  s_id_addr_ok = true;
}

static void id_addr_format(char *out, size_t len) {
  const uint8_t *v = s_id_addr;
  snprintf(out, len, "%02x:%02x:%02x:%02x:%02x:%02x", v[5], v[4], v[3], v[2], v[1], v[0]);
}

// ---------------------------------------------------------------- HID descriptors
// Keyboard only, report id 1: 8 modifier bits + 1 reserved byte + 6 key slots, plus the LED
// output report every real keyboard has. 45 bytes, fits in one MTU-sized read.
static const uint8_t kReportMap[] = {
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x01, 0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7,
    0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95, 0x01, 0x75, 0x08,
    0x81, 0x03, 0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02,
    0x95, 0x01, 0x75, 0x03, 0x91, 0x03, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x15, 0x00,
    0x25, 0x65, 0x75, 0x08, 0x95, 0x06, 0x81, 0x00, 0xC0,
};

// bcdHID 1.11, country 0, flags 0x02 = NormallyConnectable.
static const uint8_t kHidInfo[] = {0x11, 0x01, 0x00, 0x02};

// PnP ID: vendor source 2 (USB-IF), Espressif VID, our own PID, 1.00.
static const uint8_t kPnp[] = {0x02, 0xE5, 0x02, 0x00, 0x01, 0x00, 0x01};

enum ChrAttr {
  ATTR_HID_INFO = 1,  // 0x2A4A r
  ATTR_REPORT_MAP,    // 0x2A4B r
  ATTR_CONTROL,       // 0x2A4C wnr
  ATTR_PROTO_MODE,    // 0x2A4E r/wnr
  ATTR_KEY_IN,        // 0x2A4D r/n   report id 1, input
};

static uint16_t s_h_key_in;
static uint8_t s_proto_mode = 0x01;  // report protocol

static int chr_access_cb(uint16_t conn_handle, uint16_t attr_handle, ble_gatt_access_ctxt *ctxt,
                         void *arg) {
  (void)conn_handle;
  (void)attr_handle;
  switch ((int)(intptr_t)arg) {
    case ATTR_HID_INFO:
      if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR)
        return os_mbuf_append(ctxt->om, kHidInfo, sizeof kHidInfo);
      break;
    case ATTR_REPORT_MAP:
      if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR)
        return os_mbuf_append(ctxt->om, kReportMap, sizeof kReportMap);
      break;
    case ATTR_CONTROL:
      if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        st_log("ble: ctrl w");  // suspend/resume - meaningless for a device with no reports
        return 0;
      }
      break;
    case ATTR_PROTO_MODE:
      if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR)
        return os_mbuf_append(ctxt->om, &s_proto_mode, 1);
      if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint8_t v = 0x01;
        if (OS_MBUF_PKTLEN(ctxt->om) >= 1) os_mbuf_copydata(ctxt->om, 0, 1, &v);
        s_proto_mode = v;
        return 0;
      }
      break;
    case ATTR_KEY_IN:
      if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        // A read here means the host is probing for an initial report; all zeros is a valid
        // "no keys down" keyboard state.
        static const uint8_t idle[8] = {0};
        return os_mbuf_append(ctxt->om, idle, sizeof idle);
      }
      break;
    default:
      break;
  }
  return BLE_ATT_ERR_UNLIKELY;
}

// {report id, type}: 1 = keyboard id 1, type 1 = input.
static const uint8_t kRefKeyIn[2] = {0x01, 0x01};

static int dsc_access_cb(uint16_t conn_handle, uint16_t attr_handle, ble_gatt_access_ctxt *ctxt,
                         void *arg) {
  (void)conn_handle;
  (void)attr_handle;
  if (ctxt->op == BLE_GATT_ACCESS_OP_READ_DSC)
    return os_mbuf_append(ctxt->om, (const uint8_t *)arg, 2);
  return BLE_ATT_ERR_UNLIKELY;
}

static int pnp_access_cb(uint16_t conn_handle, uint16_t attr_handle, ble_gatt_access_ctxt *ctxt,
                         void *arg) {
  (void)conn_handle;
  (void)attr_handle;
  (void)arg;
  if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR)
    return os_mbuf_append(ctxt->om, kPnp, sizeof kPnp);
  return BLE_ATT_ERR_UNLIKELY;
}

// .descriptors is a mutable pointer in this NimBLE version, so nothing here can be const.
static const ble_uuid16_t kUuid2908 = BLE_UUID16_INIT(0x2908);
static ble_gatt_dsc_def kDscKeyIn[] = {
    {.uuid = &kUuid2908.u,
     .att_flags = BLE_ATT_F_READ | BLE_ATT_F_READ_ENC,
     .min_key_size = 16,
     .access_cb = dsc_access_cb,
     .arg = (void *)kRefKeyIn},
    {},
};

static const ble_uuid16_t kUuid1812 = BLE_UUID16_INIT(0x1812);
static const ble_uuid16_t kUuid2A4A = BLE_UUID16_INIT(0x2A4A);
static const ble_uuid16_t kUuid2A4B = BLE_UUID16_INIT(0x2A4B);
static const ble_uuid16_t kUuid2A4C = BLE_UUID16_INIT(0x2A4C);
static const ble_uuid16_t kUuid2A4E = BLE_UUID16_INIT(0x2A4E);
static const ble_uuid16_t kUuid2A4D = BLE_UUID16_INIT(0x2A4D);
static const ble_uuid16_t kUuid180A = BLE_UUID16_INIT(0x180A);
static const ble_uuid16_t kUuid2A50 = BLE_UUID16_INIT(0x2A50);

// Every HID attribute is encrypted-only: that is what makes iOS pair during discovery instead
// of connecting and then ignoring the device.
static const ble_gatt_chr_def kHidChrs[] = {
    {.uuid = &kUuid2A4A.u,
     .access_cb = chr_access_cb,
     .arg = (void *)(intptr_t)ATTR_HID_INFO,
     .descriptors = nullptr,
     .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC,
     .min_key_size = 16,
     .val_handle = nullptr},
    {.uuid = &kUuid2A4B.u,
     .access_cb = chr_access_cb,
     .arg = (void *)(intptr_t)ATTR_REPORT_MAP,
     .descriptors = nullptr,
     .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC,
     .min_key_size = 16,
     .val_handle = nullptr},
    {.uuid = &kUuid2A4C.u,
     .access_cb = chr_access_cb,
     .arg = (void *)(intptr_t)ATTR_CONTROL,
     .descriptors = nullptr,
     .flags = BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE_ENC,
     .min_key_size = 16,
     .val_handle = nullptr},
    {.uuid = &kUuid2A4E.u,
     .access_cb = chr_access_cb,
     .arg = (void *)(intptr_t)ATTR_PROTO_MODE,
     .descriptors = nullptr,
     .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_WRITE_NO_RSP |
              BLE_GATT_CHR_F_WRITE_ENC,
     .min_key_size = 16,
     .val_handle = nullptr},
    {.uuid = &kUuid2A4D.u,
     .access_cb = chr_access_cb,
     .arg = (void *)(intptr_t)ATTR_KEY_IN,
     .descriptors = kDscKeyIn,
     .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_NOTIFY,
     .min_key_size = 16,
     .val_handle = &s_h_key_in},
    {},
};

static const ble_gatt_chr_def kDisChrs[] = {
    {.uuid = &kUuid2A50.u,
     .access_cb = pnp_access_cb,
     .arg = nullptr,
     .descriptors = nullptr,
     .flags = BLE_GATT_CHR_F_READ,
     .min_key_size = 0,
     .val_handle = nullptr},
    {},
};

// ★槽位 2 预留给米家的 0xFE95 服务，在 begin() 里 runtime 填进去，并且**必须**
//   和 HID/DIS 一起注册：NimBLE 的 GATT server 由 host 任务的 ble_gatts_start()
//   冻结，之后 add_svcs 返回 0 但属性进不了可发现表 → 米家 App 看到不服务 → 102。
//   所以这里多留一格，真正的结束标记在 [3]。
static ble_gatt_svc_def kSvcs[4] = {
    {.type = BLE_GATT_SVC_TYPE_PRIMARY,
     .uuid = &kUuid1812.u,
     .includes = nullptr,
     .characteristics = kHidChrs},
    {.type = BLE_GATT_SVC_TYPE_PRIMARY,
     .uuid = &kUuid180A.u,
     .includes = nullptr,
     .characteristics = kDisChrs},
    {},   // [2] = 米家 0xFE95（见下）
    {},   // [3] 结束标记
};

// ---------------------------------------------------------------- helpers
static bool is_bonded_addr(const ble_addr_t *a) {
  if (!a) return false;
  ble_addr_t peers[PRESENCE_MAX + 1];
  int n = 0;
  if (ble_store_util_bonded_peers(peers, &n, PRESENCE_MAX + 1) != 0) return false;
  if (n > PRESENCE_MAX + 1) n = PRESENCE_MAX + 1;
  for (int i = 0; i < n; i++)
    if (ble_addr_cmp(&peers[i], a) == 0) return true;
  return false;
}

static void link_up(link_t *l, const ble_addr_t *addr, int8_t rssi) {
  uint8_t slot = slot_claim(addr);
  if (slot == 0xFF) {
    st_log("ble: no free slot, dropping");
    ble_gap_terminate(l->handle, BLE_ERR_CONN_REJ_RESOURCES);
    return;
  }
  l->slot = slot;
  l->bonded = true;
  l->deadline_ms = 0;
  g_st.pr_rssi[slot] = rssi;
  g_st.pr_conns++;
  g_st.pr_last_slot = slot;
  // Only an identity change is news to the state machine; a re-connect while already HOME is
  // a no-op there, which is what makes a phone that hops links harmless.
  evt_post(EVT_PR_CONN, slot, rssi, g_st.pr_name[slot]);
}

// ---------------------------------------------------------------- GAP events
static int gap_event_cb(struct ble_gap_event *event, void *arg) {
  (void)arg;
  struct ble_gap_conn_desc desc;

  // 米家 App 的 GATT 会话（0xFE95）不 bond、不做加密：先交给 mijia 模块识别，
  // 认领的事件（米家连接/断开/MTU）不再走 presence 的 stranger 踢出逻辑。
  // 普通手机连接（HOGP 回连）永远不被认领，路径与改动前完全一致。
  if (mijia_gap_event(event)) return 0;

  switch (event->type) {
    case BLE_GAP_EVENT_CONNECT: {
      st_log("ble: conn h=%u st=%d", (unsigned)event->connect.conn_handle,
             event->connect.status);
      // The record is created even when `status` is non-zero: on this host stack the connect
      // event can arrive *after* the link is already up and encrypted, carrying a stale
      // link-establishment error (measured: every reconnect reported 26, link worked fine).
      // Without a record the security request in tick() would have nothing to iterate over,
      // and link_count() would claim we are not connected.
      uint16_t h = event->connect.conn_handle;
      link_t *l = link_find(h);
      if (!l) l = link_alloc(h);
      if (!l) {
        st_log("ble: link table full");
        ble_gap_terminate(h, BLE_ERR_CONN_REJ_RESOURCES);
        return 0;
      }
      if (event->connect.status != 0) {
        if (l->slot == 0xFF && !l->deadline_ms) l->deadline_ms = millis() + 10000;
        s_adv_ms = 0;
        return 0;
      }

      int8_t rssi = 0;
      ble_gap_conn_rssi(h, &rssi);
      ADV_TEXT(link_count() >= (int)s_slot_count ? "full" : "conn");

      if (ble_gap_conn_find(h, &desc) != 0) {
        st_log("ble: find miss h=%u", (unsigned)h);
        l->deadline_ms = millis() + 10000;
        return 0;
      }
      memcpy(&s_last_addr, &desc.peer_id_addr, sizeof s_last_addr);
      s_last_valid = true;

      // A bonded peer's IRK is in the controller's resolving list, so NimBLE hands us the
      // identity address in peer_id_addr; an unknown phone's RPA stays unresolved. Either
      // signal is enough - checking both keeps Android (static address) and iOS (RPA) honest.
      bool known = desc.sec_state.bonded || is_bonded_addr(&desc.peer_id_addr) ||
                   is_bonded_addr(&desc.peer_ota_addr) ||
                   ble_addr_cmp(&desc.peer_id_addr, &desc.peer_ota_addr) != 0;
      if (known) {
        st_log("ble: link up (%d rssi)", (int)rssi);
        link_up(l, &desc.peer_id_addr, rssi);
      } else {
        // Stranger: give it the length of a pairing attempt and nothing more. Outside the
        // window it will not be bonded (ENC_CHANGE rejects it), so this is a backstop.
        l->deadline_ms = millis() + 10000;
        st_log("ble: unknown peer%s", window_open() ? " (window open)" : "");
      }
      return 0;
    }

    case BLE_GAP_EVENT_DISCONNECT: {
      // This NimBLE version reports the handle inside the saved descriptor, not at the top.
      uint16_t h = event->disconnect.conn.conn_handle;
      link_t *l = link_find(h);
      if (l && l->slot != 0xFF) evt_post(EVT_PR_DISC, l->slot, event->disconnect.reason, nullptr);
      link_free(h);
      g_st.pr_discs++;
      s_adv_on = false;
      s_adv_ms = millis();
      ADV_TEXT(link_count() ? "conn" : "adv");
      st_log("ble: disc rc=%d", event->disconnect.reason);
      return 0;
    }

    case BLE_GAP_EVENT_ENC_CHANGE: {
      uint16_t h = event->enc_change.conn_handle;
      if (ble_gap_conn_find(h, &desc) != 0) {
        st_log("ble: enc h=%u find miss", (unsigned)h);
        return 0;
      }
      link_t *l = link_find(h);
      st_log("ble: enc h=%u %u/%u link=%d", (unsigned)h, (unsigned)desc.sec_state.encrypted,
             (unsigned)desc.sec_state.bonded, l ? 1 : 0);
      if (!desc.sec_state.encrypted || !desc.sec_state.bonded) return 0;
      // ENC_CHANGE is authoritative for a live link: if the connect event never made it into
      // the table (a missed/rejected first attempt, a handle reused by the stack), adopt the
      // link here rather than dropping a freshly bonded member on the floor.
      if (!l) {
        l = link_alloc(h);
        if (!l) {
          st_log("ble: enc but no link slot");
          return 0;
        }
      }
      // A re-encryption on a link we already counted (iOS re-establishes encryption on a
      // restored link) must not be reported twice - presence_sm would ignore it anyway, but
      // the counters and the log would lie.
      if (l->bonded && l->slot != 0xFF) {
        g_st.pr_bonds = nvs_bond_store_count();
        return 0;
      }

      uint8_t slot = slot_find(&desc.peer_id_addr);
      if (slot == 0xFF) {
        if (!window_open()) {
          // Paired while the window was closed: not a member. Undo it rather than silently
          // adopting whoever happens to be in radio range.
          st_log("ble: bond rejected (window closed)");
          ble_store_util_delete_peer(&desc.peer_id_addr);
          ble_gap_terminate(h, BLE_ERR_AUTH_FAIL);
          return 0;
        }
        slot = slot_claim(&desc.peer_id_addr);
      }
      if (slot == 0xFF) {
        st_log("ble: no slot for bonded peer");
        ble_gap_terminate(h, BLE_ERR_CONN_REJ_RESOURCES);
        return 0;
      }
      int8_t rssi = 0;
      ble_gap_conn_rssi(h, &rssi);
      l->slot = slot;
      l->bonded = true;
      l->deadline_ms = 0;
      g_st.pr_bonds = nvs_bond_store_count();
      g_st.pr_rssi[slot] = rssi;
      g_st.pr_conns++;
      g_st.pr_last_slot = slot;
      memcpy(&s_last_addr, &desc.peer_id_addr, sizeof s_last_addr);
      s_last_valid = true;
      nvs_bond_store_mark_dirty();  // the write callbacks already flagged it; be explicit
      st_log("ble: slot%u %s paired, %u bonds", (unsigned)slot, g_st.pr_name[slot],
             (unsigned)g_st.pr_bonds);
      evt_post(EVT_PR_CONN, slot, rssi, g_st.pr_name[slot]);
      return 0;
    }

    case BLE_GAP_EVENT_SUBSCRIBE:
      st_log("ble: sub n=%u", (unsigned)event->subscribe.cur_notify);
      return 0;

    case BLE_GAP_EVENT_MTU:
      st_log("ble: mtu %u", (unsigned)event->mtu.value);
      return 0;

    case BLE_GAP_EVENT_REPEAT_PAIRING:
      // The phone kept a bond we no longer have (fresh flash, or our NVS copy was rejected).
      // Drop our stale half and let it pair again instead of failing forever.
      if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0)
        ble_store_util_delete_peer(&desc.peer_id_addr);
      st_log("ble: repeat pairing");
      return BLE_GAP_REPEAT_PAIRING_RETRY;

    default:
      return 0;
  }
}

// ---------------------------------------------------------------- advertising
static void adv_start(void) {
  static const ble_uuid16_t uuid_hid = BLE_UUID16_INIT(0x1812);
  struct ble_hs_adv_fields f = {};
  f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
  f.uuids16 = &uuid_hid;
  f.num_uuids16 = 1;
  f.uuids16_is_complete = 1;

  struct ble_hs_adv_fields sr = {};
  sr.name = (const uint8_t *)s_name;
  sr.name_len = (uint8_t)strlen(s_name);
  sr.name_is_complete = 1;
  sr.appearance_is_present = 1;
  sr.appearance = PRESENCE_APPEARANCE;

  if (ble_gap_adv_set_fields(&f) != 0 || ble_gap_adv_rsp_set_fields(&sr) != 0) {
    s_adv_ms = 0;
    return;
  }
  struct ble_gap_adv_params p = {};
  p.conn_mode = BLE_GAP_CONN_MODE_UND;
  p.disc_mode = BLE_GAP_DISC_MODE_GEN;
  int rc = ble_gap_adv_start(s_addr_type, nullptr, BLE_HS_FOREVER, &p, gap_event_cb, nullptr);
  // This NimBLE keeps a legacy advertiser running across connections (it is what lets 3 phones
  // link up in turn), so starting it again is answered with EALREADY rather than a fresh start.
  // Both outcomes mean "on air"; only a real error is retried, and only when it changes.
  if (rc == 0 || rc == BLE_HS_EALREADY) {
    s_adv_on = true;
    if (rc == 0) {
      g_st.pr_adv++;
      st_log("ble: adv");
    }
  } else {
    if (rc != s_adv_rc) st_log("ble: adv rc=%d", rc);
    s_adv_rc = (int8_t)rc;
    s_adv_ms = 0;  // try again next second
  }
}

// Ask the stack rather than trust a flag: a connect, a failed connect and a disconnect each
// change the advertiser's state, and any local copy of that state eventually disagrees.
static void adv_poll(void) {
  if (!s_synced) return;
  if (s_radio_off) {
    if (ble_gap_adv_active()) ble_gap_adv_stop();
    s_adv_on = false;
    ADV_TEXT("off");
    return;
  }
  int n = link_count();
  // 满槽时本来该停广播；唯一例外是米家模块正占用空口发一帧（135~270 ms 的突发）。
  // 那几帧里承载的往往正是"最后一个成员回家"这条边沿——把它掐掉，米家的自动化就
  // 永远看不到"全家都在家"的最后一跳。突发结束后 mijia 自己会把广播停掉。
  if (n >= (int)s_slot_count && !mijia_adv_busy()) {
    if (ble_gap_adv_active()) ble_gap_adv_stop();
    s_adv_on = false;
    ADV_TEXT("full");
    return;
  }
  ADV_TEXT(mijia_adv_busy() ? "mj" : (window_open() ? "pair" : (n ? "conn" : "adv")));

  if (ble_gap_adv_active()) {
    s_adv_on = true;
    return;
  }
  s_adv_on = false;
  uint32_t now = millis();
  if (s_adv_ms && now - s_adv_ms < PRESENCE_ADV_RETRY_MS) return;
  s_adv_ms = now;
  adv_start();
}

// ---------------------------------------------------------------- host lifecycle
static void on_sync(void) {
  // Set our random static address before anything else uses the identity; infer_auto() then
  // reports RANDOM and every adv/connect inherits it.
  if (s_id_addr_ok) {
    int rc = ble_hs_id_set_rnd(s_id_addr);
    if (rc != 0) st_log("ble: set_rnd rc=%d", rc);
  }
  ble_hs_util_ensure_addr(0);
  ble_hs_id_infer_auto(0, &s_addr_type);
  // Bonds must be back in the store *before* the first phone connects; doing it here (not in
  // begin()) is what lets ble_store_write_peer_sec push the peer IRKs into the controller.
  nvs_bond_store_load();
  g_st.pr_bonds = nvs_bond_store_count();
  s_synced = true;
  s_adv_ms = 0;
  char a[20];
  id_addr_format(a, sizeof a);
  st_log("ble: sync %s %u bonds", a, (unsigned)g_st.pr_bonds);
}

static void on_reset(int reason) {
  s_synced = false;
  s_adv_on = false;
  st_log("ble: reset %d", reason);
}

static void host_task(void *param) {
  (void)param;
  nimble_port_run();  // returns only after nimble_port_stop(), which we never call
  nimble_port_freertos_deinit();
}

// ---------------------------------------------------------------- public
bool ble_presence_begin(const char *name) {
#if !PRESENCE_ENABLE
  (void)name;
  return false;
#else
  if (name && *name) s_name = name;
  for (uint8_t i = 0; i < PRESENCE_MAX; i++) s_links[i].handle = BLE_HS_CONN_HANDLE_NONE;
  s_slot_count = presence_sm_slots();
  if (!s_slot_count || s_slot_count > PRESENCE_MAX) s_slot_count = PRESENCE_MAX;
  slot_load();
  id_addr_load();

  int rc = nimble_port_init();
  if (rc != 0) {
    st_log("ble: init rc=%d", rc);
    return false;
  }

  // Just Works + bonding + Secure Connections. MITM is off because there is no keypad to
  // compare a passkey on; the pairing window is what gates who may bond.
  ble_hs_cfg.sync_cb = on_sync;
  ble_hs_cfg.reset_cb = on_reset;
  ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
  ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
  ble_hs_cfg.sm_bonding = 1;
  ble_hs_cfg.sm_mitm = 0;
  ble_hs_cfg.sm_sc = 1;
  ble_hs_cfg.sm_our_key_dist = BLE_HS_KEY_DIST_ENC_KEY | BLE_HS_KEY_DIST_ID_KEY;
  ble_hs_cfg.sm_their_key_dist = BLE_HS_KEY_DIST_ENC_KEY | BLE_HS_KEY_DIST_ID_KEY;

  ble_svc_gap_init();
  ble_svc_gatt_init();
  ble_svc_gap_device_name_set(s_name);
  ble_svc_gap_device_appearance_set(PRESENCE_APPEARANCE);

  // 米家的 0xFE95 必须在 host 启动前并进来（GATT server 一旦 ble_gatts_start()
  // 就冻结，之后追加的服务客户端枚举不到 —— 这是米家 102 的真正根因）。
  const ble_gatt_svc_def *mj = mijia_svc_def();
  if (mj && mj[0].uuid) {
    kSvcs[2] = mj[0];
    st_log("ble: mj svc merged into gatt cfg");
  }

  rc = ble_gatts_count_cfg(kSvcs);
  if (rc == 0) rc = ble_gatts_add_svcs(kSvcs);
  if (rc != 0) {
    st_log("ble: gatt rc=%d", rc);
    return false;
  }
  // 告诉米家模块：服务已经随 presence 一起注册好了，begin() 里不要再 add_svcs
  mijia_gatt_pre_registered(mj && mj[0].uuid);

  ble_store_config_init();
  nvs_bond_store_begin();  // must follow ble_store_config_init(): we wrap its three callbacks
  nimble_port_freertos_init(host_task);

  // Bounded wait for sync: on_sync restores the bonds and flips s_synced. If the controller
  // never comes up the rest of the firmware keeps running with presence unavailable.
  for (int i = 0; i < 200 && !s_synced; i++) delay(10);

  s_started = true;
  g_st.pr_bonds = nvs_bond_store_count();
  ADV_TEXT(s_synced ? "adv" : "off");
  st_log("ble: up %s bonds=%u slots=%u", s_synced ? "sync" : "nosync", (unsigned)g_st.pr_bonds,
         (unsigned)s_slot_count);
  return s_synced;
#endif
}

void ble_presence_tick(void) {
  if (!s_started) return;
  uint32_t now = millis();

  if (window_open() && (int32_t)(now - s_pair_until) >= 0) {
    s_pair_until = 0;
    st_log("ble: window closed");
  }
  g_st.pr_pair_window = window_open();
  g_st.pr_pair_left_s = window_open() ? (uint16_t)((s_pair_until - now) / 1000) : 0;

  // Unbonded links do not get to sit in the table: with only 3 slots, a stuck half-open link
  // from a neighbour's phone would evict a family member.
  for (uint8_t i = 0; i < PRESENCE_MAX; i++) {
    link_t *l = &s_links[i];
    if (l->handle == BLE_HS_CONN_HANDLE_NONE) continue;
    // 米家 App 的会话由 mijia 模块自己管（它不 bond、也不该被 security request 打扰）。
    if (l->foreign) continue;

    // Most hosts start encryption on their own once they hit the encrypted-only HID
    // attributes, but "most" is not "all": ask once, 2 s in, so presence does not depend on
    // the phone's GATT client doing the right thing. Only ask when the peer is a known bond or
    // while the pairing window is open - otherwise this would pop a pairing prompt on every
    // neighbour's phone that happens to connect.
    if (!l->bonded && !l->sec_tried && now - l->up_ms > 2000) {
      struct ble_gap_conn_desc d;
      bool member = window_open();
      if (!member && ble_gap_conn_find(l->handle, &d) == 0)
        member = is_bonded_addr(&d.peer_id_addr) || is_bonded_addr(&d.peer_ota_addr);
      l->sec_tried = true;
      if (member) {
        int rc = ble_gap_security_initiate(l->handle);
        st_log("ble: sec req %d", rc);
      }
    }

    if (l->bonded || !l->deadline_ms) continue;
    if ((int32_t)(now - l->deadline_ms) < 0) continue;
    l->deadline_ms = 0;
    st_log("ble: unbonded link timeout");
    ble_gap_terminate(l->handle, BLE_ERR_AUTH_FAIL);
  }

  slot_save();
  nvs_bond_store_tick();

  adv_poll();
}

void ble_presence_pair_window(uint32_t ms) {
  if (!ms) ms = PRESENCE_PAIR_WINDOW_MS;
  s_pair_until = millis() + ms;
  st_log("ble: window %us", (unsigned)(ms / 1000));
}

uint8_t ble_presence_bonds(void) { return nvs_bond_store_count(); }

bool ble_presence_unpair(uint8_t slot) {
  const ble_addr_t *a = slot_addr(slot);
  if (!a) return false;

  ble_addr_t addr;
  memcpy(&addr, a, sizeof addr);

  for (uint8_t i = 0; i < PRESENCE_MAX; i++) {
    if (s_links[i].slot != slot) continue;
    ble_gap_terminate(s_links[i].handle, BLE_ERR_REM_USER_CONN_TERM);
  }
  slot_clear(slot);
  ble_store_util_delete_peer(&addr);  // goes through our wrapper -> the NVS copy follows
  nvs_bond_store_mark_dirty();
  // Say "away" rather than leaving 米家 showing the last value forever: an unbound member is
  // not home as far as this system can tell, and a stale 在家 would silently disable every
  // automation that depends on it.
  presence_sm_force(slot, false);
  g_st.pr_bonds = nvs_bond_store_count();
  slot_save();
  st_log("ble: slot%u unpaired", (unsigned)slot);
  return true;
}

bool ble_presence_bind_slot(uint8_t slot) {
  if (slot >= PRESENCE_MAX || !s_last_valid) return false;
  // One phone, one slot: release whatever this slot held, and whatever slot this phone held.
  uint8_t old = slot_find(&s_last_addr);
  if (old != 0xFF && old != slot) slot_clear(old);
  slot_set(slot, &s_last_addr);
  slot_save();
  st_log("ble: slot%u <= last peer", (unsigned)slot);
  return true;
}

bool ble_presence_slot_desc(uint8_t slot, char *out, size_t len) {
  if (!out || !len) return false;
  const ble_addr_t *a = slot_addr(slot);
  if (!a) {
    out[0] = 0;
    return false;
  }
  const uint8_t *v = a->val;
  snprintf(out, len, "%c %02x%02x%02x%02x%02x%02x", a->type ? 'R' : 'P', v[5], v[4], v[3], v[2],
           v[1], v[0]);
  return true;
}

// New random static address + NVS, so peers that still hold a stale bond stop retrying.
static void id_addr_rotate(void) {
  if (s_synced && ble_gap_adv_active()) {
    ble_gap_adv_stop();
    delay(20);  // the stop is asynchronous in the host; HCI needs it gone before set_rnd
  }
  id_addr_make();
  nvs_handle_t h;
  if (nvs_open("prid", NVS_READWRITE, &h) == ESP_OK) {
    nvs_set_blob(h, "addr", s_id_addr, sizeof s_id_addr);
    nvs_commit(h);
    nvs_close(h);
  }
  s_adv_ms = 0;
  if (!s_synced) return;
  int rc = ble_hs_id_set_rnd(s_id_addr);
  if (rc == 0) ble_hs_id_infer_auto(0, &s_addr_type);
  char a[20];
  id_addr_format(a, sizeof a);
  st_log("ble: addr %s rc=%d", a, rc);
}

void ble_presence_forget_all(void) {
  ble_store_clear();
  nvs_bond_store_mark_dirty();
  for (uint8_t i = 0; i < PRESENCE_MAX; i++) {
    slot_clear(i);
    presence_sm_force(i, false);  // published as 离家, see unpair()
  }
  // Drop the live links too: they were established under the old address, and after the
  // rotation the peer cannot keep using them anyway.
  for (uint8_t i = 0; i < PRESENCE_MAX; i++) {
    if (s_links[i].handle == BLE_HS_CONN_HANDLE_NONE) continue;
    ble_gap_terminate(s_links[i].handle, BLE_ERR_REM_USER_CONN_TERM);
  }
  g_st.pr_online = 0;
  g_st.pr_bonds = 0;
  s_last_valid = false;
  slot_save();
  id_addr_rotate();
  st_log("ble: all bonds forgotten");
}

bool ble_presence_connected(uint8_t slot) {
  for (uint8_t i = 0; i < PRESENCE_MAX; i++)
    if (s_links[i].slot == slot && s_links[i].handle != BLE_HS_CONN_HANDLE_NONE) return true;
  return false;
}

void ble_presence_drop(void) {
  int n = 0;
  for (uint8_t i = 0; i < PRESENCE_MAX; i++) {
    if (s_links[i].handle == BLE_HS_CONN_HANDLE_NONE) continue;
    ble_gap_terminate(s_links[i].handle, BLE_ERR_REM_USER_CONN_TERM);
    n++;
  }
  st_log("ble: dropped %d link(s)", n);
}

void ble_presence_radio(bool on) {
  s_radio_off = !on;
  s_adv_ms = 0;  // let the next tick act immediately instead of waiting out the retry gap
  if (!on) {
    // Stop advertising first, then drop: the other order invites an instant reconnect that
    // would eat the away debounce we are trying to observe.
    if (ble_gap_adv_active()) ble_gap_adv_stop();
    s_adv_on = false;
    for (uint8_t i = 0; i < PRESENCE_MAX; i++) {
      if (s_links[i].handle == BLE_HS_CONN_HANDLE_NONE) continue;
      ble_gap_terminate(s_links[i].handle, BLE_ERR_REM_USER_CONN_TERM);
    }
  }
  st_log("ble: radio %s", on ? "on" : "off");
}

bool ble_presence_radio_on(void) { return !s_radio_off; }

// ---------------------------------------------------------------- mijia co-exist
// 米家模块轮流使用这个广播实例：它装 MiBeacon 帧时先 stop，用完调这里把 HOGP
// 字段装回去。内容设置复用 adv_start（字段 + 启动一体），等于"广播回到 HOGP 模式"。
bool ble_presence_adv_restore(void) {
  if (s_radio_off) return false;   // 诊断关了广播就别自己拉起来
  if (link_count() >= (int)s_slot_count) return false;   // 满槽：adv 本来就该停
  adv_start();
  // adv_start 只装字段+启动，不改连接态；s_adv_ms 记一下，tick 的重试节奏不乱
  s_adv_ms = millis();
  return true;
}

// 借实例发自定义字段（MiBeacon）。三条纪律，缺一条就会伤到 presence：
//   ① stop 之后必须 set→start 一次做完，不给 adv_poll 看到"停了"的机会；
//   ② 必须带 gap_event_cb——NULL 回调意味着这段窗口里连上来的手机没有任何事件，
//      presence 既不知道有人回来、也不知道它什么时候断；
//   ③ 失败/不该发时立刻回滚到 HOGP 帧，宁可这次米家帧没发出去，也不能让广播空着。
int ble_presence_adv_custom(const struct ble_hs_adv_fields *adv,
                            const struct ble_hs_adv_fields *rsp,
                            uint16_t itvl_min, uint16_t itvl_max) {
  if (!s_started || !s_synced || s_radio_off) return -1;
  // 满槽也允许借：此时 presence 已把 adv 停了，而"第三个人回家"这条边沿恰恰
  // 发生在满槽瞬间。控制器在满连接时会拒绝新的 CONNECT_IND，广播出去只会被拒，
  // 不会踢掉已连着的成员。

  if (ble_gap_adv_active()) ble_gap_adv_stop();
  if (ble_gap_adv_set_fields(adv) != 0) { adv_start(); return -3; }
  if (rsp && ble_gap_adv_rsp_set_fields(rsp) != 0) { adv_start(); return -4; }

  struct ble_gap_adv_params p = {};
  p.conn_mode = BLE_GAP_CONN_MODE_UND;
  p.disc_mode = BLE_GAP_DISC_MODE_GEN;
  p.itvl_min = itvl_min;
  p.itvl_max = itvl_max;
  int rc = ble_gap_adv_start(s_addr_type, nullptr, BLE_HS_FOREVER, &p, gap_event_cb, nullptr);
  if (rc != 0 && rc != BLE_HS_EALREADY) {
    adv_start();
    return rc;
  }
  s_adv_on = true;
  s_adv_ms = millis();
  return 0;
}

bool ble_presence_link_hold(uint16_t conn_handle) {
  link_t *l = link_find(conn_handle);
  if (!l) return false;
  l->foreign = true;
  l->deadline_ms = 0;    // 取消 10 s 陌生设备踢出
  l->sec_tried = true;   // 不再向它发 security request（米家 App 不配对、不加密）
  return true;
}

void ble_presence_link_release(uint16_t conn_handle) {
  link_t *l = link_find(conn_handle);
  if (l) l->foreign = false;
}