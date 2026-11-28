// See haier_token.h.
//
// The login flow (per banto6/haier client.py, verified against the wire):
//   POST /api-gw/oauthserver/account/v1/login  {"username":..,"password":..}
//   -> {"retCode":"00000","data":{"tokenInfo":{"accountToken":..,"refreshToken":..,"expiresIn":s}}}
// Refresh is the same shape with {"refreshToken":..} at .../refreshToken.
// One gotcha from the reference: the *login* call only works over the wxapp channel
// (client.py logs in with the APP pair but the wxapp pair works too and is what the default
// appSource assumes); the refresh MUST use the pair that issued the token, so app_source is
// persisted with the token and honoured on every refresh.
#include "haier_token.h"

#include <initializer_list>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "haier_json.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs.h"

#include "../config.h"
#include "../evt/evt.h"
#include "../net/status.h"
#include "../net/wifi_sta.h"
#include "../secrets.h"
#include "haier_api.h"
#include "haier_http.h"
#include "haier_sign.h"

#define HR_TASK_STACK 10240
#define HR_TASK_PRIO 2
#define HR_Q_DEPTH 6
#define HR_NS "haier"
#define HR_NVS_AT "at"
#define HR_NVS_RT "rt"
#define HR_NVS_EXP "exp_s"      // unix seconds (absolute)
#define HR_NVS_CID "cid"
#define HR_NVS_SRC "src"
#define HR_NVS_DEV "dev"        // wash deviceId (M3 discovery) - drum 1, kept for the M4 single path
#define HR_NVS_USR "usr"        // account (NVS wins over secrets.h)
#define HR_NVS_PWD "pwd"
#define HR_TOK_CAP 512          // tokens observed ~180..256 chars; 512 with margin
#define HR_CID_CAP 40
#define HR_USR_CAP 40
#define HR_PWD_CAP 64

typedef enum { HR_CMD_LOGIN = 1, HR_CMD_REFRESH, HR_CMD_DISCOVER } hr_cmd_t;

typedef struct {
  uint8_t cmd;
} hr_qmsg_t;

static QueueHandle_t s_q;
static char s_at[HR_TOK_CAP];      // access token
static char s_rt[HR_TOK_CAP];      // refresh token
static char s_cid[HR_CID_CAP];     // clientId (a uuid the server hands back / we generate)
static char s_src[8];              // "wxapp" / "app"
static uint32_t s_exp_at_s;        // absolute expiry (unix)
static uint32_t s_retry_at_ms;     // backoff deadline
static uint32_t s_backoff_ms;
static bool s_has_token;
static bool s_logged_in_boot;      // one login per boot unless forced
static char s_usr[HR_USR_CAP];     // account from NVS, "" = fall back to secrets.h
static char s_pwd[HR_PWD_CAP];

static void set_tok_state(uint8_t st, const char *label) {
  g_st.hr_token = st;
  strncpy(g_st.hr_token_state, label, sizeof g_st.hr_token_state - 1);
  g_st.hr_token_state[sizeof g_st.hr_token_state - 1] = 0;
}

static void set_exp(uint32_t expires_in_s) {
  s_exp_at_s = (uint32_t)time(nullptr) + expires_in_s;
  int32_t left = (int32_t)(s_exp_at_s - (uint32_t)time(nullptr));
  g_st.hr_expire_s = left > 0 ? (uint32_t)left : 0;
}

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// ------------------------------------------------------------------ NVS
static bool nvs_save_token(void) {
  nvs_handle_t h;
  if (nvs_open(HR_NS, NVS_READWRITE, &h) != ESP_OK) return false;
  bool ok = nvs_set_str(h, HR_NVS_AT, s_at) == ESP_OK && nvs_set_str(h, HR_NVS_RT, s_rt) == ESP_OK &&
            nvs_set_str(h, HR_NVS_CID, s_cid) == ESP_OK && nvs_set_str(h, HR_NVS_SRC, s_src) == ESP_OK &&
            nvs_set_u32(h, HR_NVS_EXP, s_exp_at_s) == ESP_OK;
  ok = ok && nvs_commit(h) == ESP_OK;
  nvs_close(h);
  return ok;
}

static bool nvs_load_token(void) {
  nvs_handle_t h;
  if (nvs_open(HR_NS, NVS_READONLY, &h) != ESP_OK) return false;
  size_t n;
  bool ok = true;
  n = sizeof s_at;
  ok = ok && nvs_get_str(h, HR_NVS_AT, s_at, &n) == ESP_OK && s_at[0];
  n = sizeof s_rt;
  ok = ok && nvs_get_str(h, HR_NVS_RT, s_rt, &n) == ESP_OK && s_rt[0];
  n = sizeof s_cid;
  ok = ok && nvs_get_str(h, HR_NVS_CID, s_cid, &n) == ESP_OK && s_cid[0];
  n = sizeof s_src;
  if (nvs_get_str(h, HR_NVS_SRC, s_src, &n) != ESP_OK || !s_src[0]) strcpy(s_src, HAIER_APP_SOURCE_WXAPP);
  ok = ok && nvs_get_u32(h, HR_NVS_EXP, &s_exp_at_s) == ESP_OK;
  nvs_close(h);
  return ok;
}

void haier_token_clear(void) {
  nvs_handle_t h;
  if (nvs_open(HR_NS, NVS_READWRITE, &h) == ESP_OK) {
    // Token + discovered devices go; the account stays (unbinding is not logging out).
    for (const char *k : {HR_NVS_AT, HR_NVS_RT, HR_NVS_CID, HR_NVS_SRC, HR_NVS_EXP, HR_NVS_DEV,
                          "drn", "dr0", "dr1", "dr2", "dn0", "dn1", "dn2"})
      nvs_erase_key(h, k);
    nvs_commit(h);
    nvs_close(h);
  }
  s_has_token = false;
  set_tok_state(HR_TOK_NONE, "none");
}

// Wash device id persistence (used by M3 discovery + M4 subscribe/control).
bool haier_dev_id_get(char *out, size_t cap) {
  nvs_handle_t h;
  if (nvs_open(HR_NS, NVS_READONLY, &h) != ESP_OK) return false;
  size_t n = cap;
  bool ok = nvs_get_str(h, HR_NVS_DEV, out, &n) == ESP_OK && out[0];
  nvs_close(h);
  return ok;
}

bool haier_dev_id_set(const char *id) {
  nvs_handle_t h;
  if (nvs_open(HR_NS, NVS_READWRITE, &h) != ESP_OK) return false;
  bool ok = nvs_set_str(h, HR_NVS_DEV, id) == ESP_OK && nvs_commit(h) == ESP_OK;
  nvs_close(h);
  return ok;
}

// ------------------------------------------------------------------ account in NVS
// Why this exists: HAIER_USER/HAIER_PASS in secrets.h is a compile-time secret, so every password
// change means a rebuild, and a repo copy of the file is one `git add -A` away from leaking. The
// CLI can write the pair into NVS once instead and the login path prefers it.
//
// Caveat, stated rather than hidden: NVS is plain flash (no NVS encryption keys on this board),
// so anyone with the .bin dump can read the password. That is the same exposure as secrets.h in
// the image, minus the repo. It is a home appliance account, and the alternative - typing the
// password after every cold boot - is worse in practice.
static bool nvs_save_account(void) {
  nvs_handle_t h;
  if (nvs_open(HR_NS, NVS_READWRITE, &h) != ESP_OK) return false;
  bool ok = nvs_set_str(h, HR_NVS_USR, s_usr) == ESP_OK && nvs_set_str(h, HR_NVS_PWD, s_pwd) == ESP_OK &&
            nvs_commit(h) == ESP_OK;
  nvs_close(h);
  return ok;
}

static void nvs_load_account(void) {
  nvs_handle_t h;
  if (nvs_open(HR_NS, NVS_READONLY, &h) != ESP_OK) return;
  size_t n = sizeof s_usr;
  if (nvs_get_str(h, HR_NVS_USR, s_usr, &n) != ESP_OK) s_usr[0] = 0;
  n = sizeof s_pwd;
  if (nvs_get_str(h, HR_NVS_PWD, s_pwd, &n) != ESP_OK) s_pwd[0] = 0;
  nvs_close(h);
  if (!s_usr[0] || !s_pwd[0]) {  // a half-written pair is not an account
    s_usr[0] = s_pwd[0] = 0;
  }
}

bool haier_token_set_account(const char *user, const char *pass) {
  if (!user || !user[0] || !pass || !pass[0]) return false;
  if (strlen(user) >= sizeof s_usr || strlen(pass) >= sizeof s_pwd) return false;
  strcpy(s_usr, user);
  strcpy(s_pwd, pass);
  strncpy(g_st.hr_user, s_usr, sizeof g_st.hr_user - 1);
  g_st.hr_user[sizeof g_st.hr_user - 1] = 0;
  // A new account invalidates whatever token the old one left behind.
  s_has_token = false;
  s_backoff_ms = 0;
  s_retry_at_ms = 0;
  set_tok_state(HR_TOK_NONE, "acct");
  return nvs_save_account();
}

bool haier_account_get(char *user, size_t cap, bool *has_pass) {
  if (has_pass) *has_pass = s_pwd[0] != 0;
  if (!s_usr[0]) {
    if (user && cap) user[0] = 0;
    return false;
  }
  if (user && cap) {
    strncpy(user, s_usr, cap - 1);
    user[cap - 1] = 0;
  }
  return true;
}

void haier_account_clear(void) {
  nvs_handle_t h;
  if (nvs_open(HR_NS, NVS_READWRITE, &h) == ESP_OK) {
    for (const char *k : {HR_NVS_USR, HR_NVS_PWD}) nvs_erase_key(h, k);
    nvs_commit(h);
    nvs_close(h);
  }
  s_usr[0] = s_pwd[0] = 0;
  g_st.hr_user[0] = 0;
}

// ------------------------------------------------------------------ request
static void app_keys(const char **id, const char **key) {
  if (strcmp(s_src, HAIER_APP_SOURCE_APP) == 0) {
    *id = HAIER_APPID_APP;
    *key = HAIER_APPKEY_APP;
  } else {
    *id = HAIER_APPID_WXAPP;
    *key = HAIER_APPKEY_WXAPP;
  }
}

// Build headers for a signed call. `token` is the accessToken to present (may be "" for login).
static size_t build_headers(char *out, size_t cap, const char *token, const char *body,
                            const char *url) {
  const char *id, *key;
  app_keys(&id, &key);
  if (!s_cid[0]) snprintf(s_cid, sizeof s_cid, "esp32mi-%06lx", (unsigned long)(esp_random() & 0xFFFFFF));
  return haier_common_headers(out, cap, token, s_cid, id, key, body, url);
}

// POST one JSON body with sign headers; parse the retCode envelope.
// Returns 0 on retCode==00000; >0 = business error; <0 = transport error.
static int do_post_json(const char *url, const char *body, const char *token_presented) {
  char hdrs[512];
  size_t hn = build_headers(hdrs, sizeof hdrs, token_presented, body, url);
  if (!hn) return -1;

  hr_http_result_t r;
  hr_http_post(url, hdrs, body, &r);
  g_st.hr_last_code = (int16_t)r.status;
  if (r.status != 200) {
    st_log("hr: http %d err %d", r.status, r.err);
    return -2;
  }

  const char *resp = hr_http_body();
  char rc[16] = "";
  hj_str(resp, "retCode", rc, sizeof rc);
  if (strcmp(rc, "00000") != 0) {
    char info[96] = "";
    hj_str(body, "retInfo", info, sizeof info);
    st_log("hr: retCode %.10s %.30s", rc, info);
    return 1;
  }
  return 0;
}

// Shared parse for login/refresh: extract tokenInfo into s_at/s_rt/s_exp.
static bool parse_token_info(void) {
  const char *body = hr_http_body();
  char at[HR_TOK_CAP], rt[HR_TOK_CAP];
  long exp_in = 0;
  if (!hj_str(body, "accountToken", at, sizeof at) || !hj_str(body, "refreshToken", rt, sizeof rt))
    return false;
  if (!hj_find(body, "expiresIn")) return false;
  exp_in = hj_int(body, "expiresIn", 0);
  if (!at[0] || !rt[0] || exp_in <= 0) return false;
  strncpy(s_at, at, sizeof s_at - 1);
  s_at[sizeof s_at - 1] = 0;
  strncpy(s_rt, rt, sizeof s_rt - 1);
  s_rt[sizeof s_rt - 1] = 0;
  set_exp((uint32_t)exp_in);
  s_has_token = true;
  return true;
}

// The password is user input now (CLI -> NVS), so quotes/backslashes must not be able to break
// out of the JSON string. Control bytes are dropped rather than \u-escaped: no real password
// carries them, and a truncated body is better than an invalid one.
static size_t json_escape(const char *in, char *out, size_t cap) {
  size_t o = 0;
  for (const unsigned char *p = (const unsigned char *)in; *p; p++) {
    if (o + 3 >= cap) break;
    if (*p == '"' || *p == '\\') {
      out[o++] = '\\';
      out[o++] = (char)*p;
    } else if (*p >= 0x20) {
      out[o++] = (char)*p;
    }
  }
  out[o] = 0;
  return o;
}

// NVS account first, secrets.h second: a board that has never been given a CLI account keeps the
// old compile-time behaviour, so updating the firmware does not silently drop the login.
static bool account_in_use(char *user, size_t ucap, char *pass, size_t pcap) {
  if (s_usr[0] && s_pwd[0]) {
    snprintf(user, ucap, "%s", s_usr);
    snprintf(pass, pcap, "%s", s_pwd);
    return true;
  }
  if (HAIER_USER[0] && HAIER_PASS[0]) {
    snprintf(user, ucap, "%s", HAIER_USER);
    snprintf(pass, pcap, "%s", HAIER_PASS);
    return true;
  }
  return false;
}

static bool attempt_login(void) {
  char user[HR_USR_CAP * 2 + 4], pass[HR_PWD_CAP * 2 + 4];
  if (!account_in_use(user, sizeof user, pass, sizeof pass)) {
    st_log("hr: no account (haier user/pass or secrets.h)");
    g_st.hr_fails++;
    return false;
  }
  char ue[HR_USR_CAP * 2 + 4], pe[HR_PWD_CAP * 2 + 4];
  json_escape(user, ue, sizeof ue);
  json_escape(pass, pe, sizeof pe);
  snprintf(g_st.hr_user, sizeof g_st.hr_user, "%s", user);

  char body[224];
  int n = snprintf(body, sizeof body, "{\"username\":\"%s\",\"password\":\"%s\"}", ue, pe);
  if (n <= 0 || (size_t)n >= sizeof body) {
    st_log("hr: login body overflow");
    g_st.hr_fails++;
    return false;
  }

  set_tok_state(HR_TOK_LOADING, "login");
  int rc = do_post_json(HAIER_LOGIN_URL, body, "");
  if (rc == 0 && parse_token_info()) {
    strcpy(s_src, HAIER_APP_SOURCE_WXAPP);  // this firmware only logs in over wxapp
    nvs_save_token();
    g_st.hr_logins++;
    set_tok_state(HR_TOK_READY, "ready");
    st_log("hr: login ok, exp %lus", (unsigned long)g_st.hr_expire_s);
    evt_post(EVT_HR_TOKEN, HR_TOK_READY, 0, "login");
    return true;
  }
  g_st.hr_fails++;
  set_tok_state(HR_TOK_FAILED, "failed");
  return false;
}

static bool attempt_refresh(void) {
  char body[HR_TOK_CAP + 48];
  int n = snprintf(body, sizeof body, "{\"refreshToken\":\"%s\"}", s_rt);
  if (n <= 0 || (size_t)n >= sizeof body) return false;

  set_tok_state(HR_TOK_REFRESHING, "refresh");
  int rc = do_post_json(HAIER_REFRESH_URL, body, s_at);
  if (rc == 0 && parse_token_info()) {
    nvs_save_token();
    g_st.hr_logins++;
    set_tok_state(HR_TOK_READY, "ready");
    st_log("hr: refresh ok, exp %lus", (unsigned long)g_st.hr_expire_s);
    evt_post(EVT_HR_TOKEN, HR_TOK_READY, 0, "refresh");
    return true;
  }
  g_st.hr_fails++;
  // 43005-style auth trouble means the refresh token is dead: fall back to a login next.
  return false;
}

// ------------------------------------------------------------------ task
static void haier_task(void *) {
  bool boot_login_done = false;
  for (;;) {
    // Gate on clock + network: a sign with a stale clock is a guaranteed 403 and looks like
    // an attack to the server (rate limiting) - so wait, quietly.
    if (!net_up() || !net_time_synced()) {
      if (g_st.hr_token != HR_TOK_NONE) set_tok_state(HR_TOK_NONE, "wait");
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }

    // Drain commands (CLI / future M4 control path).
    hr_qmsg_t m;
    while (xQueueReceive(s_q, &m, 0) == pdTRUE) {
      if (m.cmd == HR_CMD_LOGIN) {
        attempt_login();
        boot_login_done = true;
        if (g_st.hr_token == HR_TOK_FAILED) s_backoff_ms = HAIER_RETRY_MIN_MS;
      } else if (m.cmd == HR_CMD_REFRESH) {
        if (!s_has_token || !attempt_refresh()) attempt_login();
      }
    }
    uint32_t now = (uint32_t)time(nullptr);
    if (s_has_token) {
      int32_t left = (int32_t)(s_exp_at_s - now);
      g_st.hr_expire_s = left > 0 ? (uint32_t)left : 0;
      // Refresh when within HAIER_TOKEN_REFRESH_MS of expiry (default 24 h before).
      if (left * 1000L < (int32_t)HAIER_TOKEN_REFRESH_MS) {
        if (g_st.hr_token != HR_TOK_FAILED || (int32_t)(now_ms() - s_retry_at_ms) >= 0) {
          if (!attempt_refresh()) {
            s_retry_at_ms = now_ms() + s_backoff_ms;
            s_backoff_ms = s_backoff_ms ? s_backoff_ms * 2 : HAIER_RETRY_MIN_MS;
            if (s_backoff_ms > HAIER_RETRY_MAX_MS) s_backoff_ms = HAIER_RETRY_MAX_MS;
          } else {
            s_backoff_ms = 0;
          }
        }
      } else if (g_st.hr_token == HR_TOK_LOADING || g_st.hr_token == HR_TOK_NONE) {
        // Came from NVS valid: announce ready once.
        set_tok_state(HR_TOK_READY, "ready");
        evt_post(EVT_HR_TOKEN, HR_TOK_READY, 0, "nvs");
      }
    } else if (!boot_login_done && g_st.hr_token != HR_TOK_FAILED) {
      attempt_login();  // no stored token: log in once
      boot_login_done = true;
      if (g_st.hr_token == HR_TOK_FAILED) s_retry_at_ms = now_ms() + HAIER_RETRY_MIN_MS;
    }

    vTaskDelay(pdMS_TO_TICKS(5000));
  }
}

// ------------------------------------------------------------------ public
void haier_token_begin(void) {
  if (s_q) return;
  s_q = xQueueCreate(HR_Q_DEPTH, sizeof(hr_qmsg_t));
  s_at[0] = s_rt[0] = s_cid[0] = 0;
  strcpy(s_src, HAIER_APP_SOURCE_WXAPP);
  set_tok_state(HR_TOK_NONE, "wait");

  nvs_load_account();
  if (s_usr[0]) {
    strncpy(g_st.hr_user, s_usr, sizeof g_st.hr_user - 1);
    st_log("hr: account from nvs %s", s_usr);
  }

  if (nvs_load_token()) {
    s_has_token = true;
    set_tok_state(HR_TOK_READY, "ready");
    int32_t left = (int32_t)(s_exp_at_s - (int32_t)time(nullptr));
    g_st.hr_expire_s = left > 0 ? (uint32_t)left : 0;
    st_log("hr: token from nvs, exp %lus", (unsigned long)g_st.hr_expire_s);
  }

  xTaskCreatePinnedToCore(haier_task, "haier", HR_TASK_STACK, nullptr, HR_TASK_PRIO, nullptr, 0);
}

void haier_token_tick(void) {}

bool haier_token_login(void) {
  if (!s_q) return false;
  hr_qmsg_t m = {HR_CMD_LOGIN};
  return xQueueSend(s_q, &m, 0) == pdTRUE;
}

bool haier_token_refresh(void) {
  if (!s_q) return false;
  hr_qmsg_t m = {HR_CMD_REFRESH};
  return xQueueSend(s_q, &m, 0) == pdTRUE;
}

bool haier_token_ready(void) { return g_st.hr_token == HR_TOK_READY; }

const char *haier_token_get(void) { return s_at; }
const char *haier_token_cid(void) { return s_cid; }
const char *haier_token_src(void) { return s_src; }
