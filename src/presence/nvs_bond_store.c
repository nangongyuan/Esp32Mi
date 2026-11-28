// See nvs_bond_store.h for why this exists. Layout of what lands in NVS:
//
//   namespace "nimbond"
//     key "peer" : hdr + n * sizeof(union ble_store_value)   peer_sec entries (the bonds)
//     key "our"  : hdr + n * ...                             our_sec entries (our LTK per peer)
//     key "ccc"  : hdr + n * ...                             CCCD subscription state
//
// The object images are memcpy'd, not field-by-field: this is a cache of a RAM structure that
// only this firmware ever produced, and the header carries the version and the element size so
// a firmware whose struct layout changed simply ignores the old snapshot (phones re-pair) instead
// of reading garbage into the security manager.
#include "nvs_bond_store.h"

#include <stdio.h>
#include <string.h>

#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "host/ble_hs.h"
#include "host/ble_store.h"
#include "store/config/ble_store_config.h"

#include "../net/status.h"

#define NB_NS "nimbond"
#define NB_VER 1
#define NB_MAX_OBJ 16          // 3 bonds + 3 our_sec + 8 cccd = 14, rounded up
#define NB_FLUSH_MIN_MS 3000   // coalesce a burst of writes (pairing writes 3 objects)

typedef struct {
  uint8_t ver;
  uint8_t n;
  uint16_t objsz;
} nb_hdr_t;

static nvs_handle_t s_nvs;
static bool s_open;
static bool s_loaded;
static volatile bool s_dirty;
static volatile uint32_t s_gen;  // bumped on every store change: a flush may race a pairing
static bool s_restoring;         // suppress the dirty flag while we refill the RAM store
static uint32_t s_flush_ms;

// Two buffers, not one: a flush runs on loopTask while load runs on the BLE host task. They
// never overlap in practice (load only happens once, at sync, before anyone pairs), but the
// cost of not relying on that is 1.3 KB of .bss.
static union ble_store_value s_vals[NB_MAX_OBJ];
static uint8_t s_blob_w[sizeof(nb_hdr_t) + NB_MAX_OBJ * sizeof(union ble_store_value)];
static uint8_t s_blob_r[sizeof(nb_hdr_t) + NB_MAX_OBJ * sizeof(union ble_store_value)];

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// ---------------------------------------------------------------- wrappers
// Read has nothing to observe; write/delete are the events that make the NVS copy stale.
static int wrap_read(int obj_type, const union ble_store_key *key, union ble_store_value *val) {
  return ble_store_config_read(obj_type, key, val);
}

static int wrap_write(int obj_type, const union ble_store_value *val) {
  int rc = ble_store_config_write(obj_type, val);
  if (rc == 0 && !s_restoring) {
    s_dirty = true;
    s_gen++;
  }
  return rc;
}

static int wrap_delete(int obj_type, const union ble_store_key *key) {
  int rc = ble_store_config_delete(obj_type, key);
  if (rc == 0 && !s_restoring) {
    s_dirty = true;
    s_gen++;
  }
  return rc;
}

// ---------------------------------------------------------------- snapshot
typedef struct {
  int n;
  int max;
  union ble_store_value *out;
} nb_collect_t;

static int collect_cb(int obj_type, union ble_store_value *val, void *cookie) {
  (void)obj_type;
  nb_collect_t *c = (nb_collect_t *)cookie;
  if (c->n < c->max) c->out[c->n++] = *val;
  return 0;
}

// One object class -> one NVS blob. `n` is 0 for classes we have nothing in; writing an empty
// blob is how a delete (unpair) reaches the flash: the old blob is replaced by a shorter one.
static bool flush_class(const char *key, int obj_type, int *out_n) {
  nb_collect_t c = {0, NB_MAX_OBJ, s_vals};
  int rc = ble_store_iterate(obj_type, collect_cb, &c);
  if (rc != 0 && rc != BLE_HS_ENOENT) {
    st_log("nb: iterate %s rc=%d", key, rc);
    return false;
  }
  if (out_n) *out_n = c.n;

  nb_hdr_t h = {NB_VER, (uint8_t)c.n, (uint16_t)sizeof(union ble_store_value)};
  size_t body = (size_t)c.n * sizeof(union ble_store_value);
  memcpy(s_blob_w, &h, sizeof h);
  if (body) memcpy(s_blob_w + sizeof h, s_vals, body);

  esp_err_t err = nvs_set_blob(s_nvs, key, s_blob_w, sizeof h + body);
  if (err != ESP_OK) {
    st_log("nb: set %s err=%d", key, (int)err);
    return false;
  }
  return true;
}

static void flush_all(void) {
  uint32_t gen = s_gen;
  s_dirty = false;
  int np = 0, no = 0, nc = 0;
  bool ok = flush_class("peer", BLE_STORE_OBJ_TYPE_PEER_SEC, &np);
  ok = flush_class("our", BLE_STORE_OBJ_TYPE_OUR_SEC, &no) && ok;
  ok = flush_class("ccc", BLE_STORE_OBJ_TYPE_CCCD, &nc) && ok;
  if (ok) {
    esp_err_t err = nvs_commit(s_nvs);
    if (err != ESP_OK) {
      st_log("nb: commit err=%d", (int)err);
      s_dirty = true;
    } else {
      st_log("nb: saved %d/%d/%d", np, no, nc);
    }
  } else {
    s_dirty = true;  // retry on the next tick; a failed write must not look like "saved"
  }
  // A pairing that finished while we were writing leaves newer state behind: keep dirty.
  if (gen != s_gen) s_dirty = true;
}

static int load_class(const char *key, int obj_type) {
  size_t len = sizeof s_blob_r;
  if (nvs_get_blob(s_nvs, key, s_blob_r, &len) != ESP_OK || len < sizeof(nb_hdr_t)) return 0;

  nb_hdr_t h;
  memcpy(&h, s_blob_r, sizeof h);
  if (h.ver != NB_VER || h.objsz != sizeof(union ble_store_value)) {
    st_log("nb: %s snapshot v%u/%u ignored", key, (unsigned)h.ver, (unsigned)h.objsz);
    return 0;
  }
  if (h.n > NB_MAX_OBJ || len < sizeof h + (size_t)h.n * h.objsz) return 0;

  int ok = 0;
  for (int i = 0; i < h.n; i++) {
    union ble_store_value v;
    memcpy(&v, s_blob_r + sizeof h + (size_t)i * h.objsz, sizeof v);
    int rc = BLE_HS_ENOTSUP;
    switch (obj_type) {
      case BLE_STORE_OBJ_TYPE_PEER_SEC:
        // Also pushes the peer IRK into the controller's resolving list; without it an iOS
        // reconnect (RPA) would look like a stranger. ENOTSYNCED here would mean load() ran
        // before the host/controller sync, which is why the sync callback owns the call.
        rc = ble_store_write_peer_sec(&v.sec);
        break;
      case BLE_STORE_OBJ_TYPE_OUR_SEC: rc = ble_store_write_our_sec(&v.sec); break;
      case BLE_STORE_OBJ_TYPE_CCCD: rc = ble_store_write_cccd(&v.cccd); break;
      default: break;
    }
    if (rc == 0) ok++;
    else st_log("nb: %s[%d] rc=%d", key, i, rc);
  }
  return ok;
}

// ---------------------------------------------------------------- public
void nvs_bond_store_begin(void) {
  esp_err_t err = nvs_open(NB_NS, NVS_READWRITE, &s_nvs);
  if (err != ESP_OK) {
    st_log("nb: nvs_open err=%d", (int)err);
    return;  // store stays RAM-only: pairing works, persistence does not
  }
  s_open = true;
  ble_hs_cfg.store_read_cb = wrap_read;
  ble_hs_cfg.store_write_cb = wrap_write;
  ble_hs_cfg.store_delete_cb = wrap_delete;
}

int nvs_bond_store_load(void) {
  if (!s_open || s_loaded) return 0;
  s_loaded = true;

  s_restoring = true;
  int n_peer = load_class("peer", BLE_STORE_OBJ_TYPE_PEER_SEC);
  int n_our = load_class("our", BLE_STORE_OBJ_TYPE_OUR_SEC);
  int n_ccc = load_class("ccc", BLE_STORE_OBJ_TYPE_CCCD);
  s_restoring = false;
  s_dirty = false;

  g_st.pr_bonds = nvs_bond_store_count();
  st_log("nb: restored %d bond/%d our/%d ccc", n_peer, n_our, n_ccc);
  return n_peer;
}

void nvs_bond_store_tick(void) {
  if (!s_open || !s_dirty) return;
  uint32_t now = now_ms();
  if (s_flush_ms && now - s_flush_ms < NB_FLUSH_MIN_MS) return;
  s_flush_ms = now;
  flush_all();
  g_st.pr_bonds = nvs_bond_store_count();
}

uint8_t nvs_bond_store_count(void) {
  int n = 0;
  if (ble_store_util_count(BLE_STORE_OBJ_TYPE_PEER_SEC, &n) != 0) return 0;
  return n > 255 ? 255 : (uint8_t)n;
}

int nvs_bond_store_list(char out[][21], int max) {
  int n = 0;
  if (ble_store_util_count(BLE_STORE_OBJ_TYPE_PEER_SEC, &n) != 0) return 0;
  if (n > max) n = max;

  ble_addr_t peers[NB_MAX_OBJ];
  int total = 0;
  if (ble_store_util_bonded_peers(peers, &total, NB_MAX_OBJ) != 0) return 0;
  if (total > NB_MAX_OBJ) total = NB_MAX_OBJ;
  if (total > max) total = max;

  for (int i = 0; i < total; i++) {
    const uint8_t *a = peers[i].val;
    // NimBLE prints little-endian; so does everyone else's scanner. Keep it consistent.
    snprintf(out[i], 21, "%c %02x%02x%02x%02x%02x%02x", peers[i].type ? 'R' : 'P', a[5], a[4],
             a[3], a[2], a[1], a[0]);
  }
  return total;
}

void nvs_bond_store_mark_dirty(void) {
  s_dirty = true;
  s_gen++;
}
