// haier_token.h - the token lifecycle owner. Runs in its own task ("haier", core 0) because
// HTTPS here is synchronous and blocking (up to ~15 s); loopTask must never wait on it.
//
// States (g_st.hr_token):
//   0 none      no token in NVS and never logged in this boot
//   1 loading   a network attempt is in flight
//   2 ready     token valid, expiry known
//   3 refreshing
//   4 failed    last login/refresh failed; backing off HAIER_RETRY_MIN..MAX
//
// NVS namespace "haier": at/rt/exp_s/cid/app_source (+ dev: wash deviceId once discovered).
// appSource is stored with the token because the refresh_token is bound to the appId channel
// that issued it - mixing them returns 43005 (授权异常).
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  HR_TOK_NONE = 0,
  HR_TOK_LOADING,
  HR_TOK_READY,
  HR_TOK_REFRESHING,
  HR_TOK_FAILED,
} hr_tok_state_t;

void haier_token_begin(void);   // start the task; reads NVS, waits for clock+net
void haier_token_tick(void);    // loop-side: nothing yet (stats live in g_st)

// API (any task -> via the haier task's command queue; answers land in g_st + st_log):
bool haier_token_login(void);        // force a fresh login with HAIER_USER/PASS
bool haier_token_refresh(void);      // force a refresh with the stored refreshToken
bool haier_token_ready(void);        // true when state == ready
const char *haier_token_get(void);   // current accessToken or "" (valid until next state change)
const char *haier_token_cid(void);   // clientId used at login
const char *haier_token_src(void);   // "wxapp"/"app": channel that issued the token

// NVS helpers (also used by haier_client): wash deviceId persistence.
bool haier_dev_id_get(char *out, size_t cap);
bool haier_dev_id_set(const char *id);
void haier_token_clear(void);        // drop the stored token + device (keeps the account)

// Account (手机号+密码) may live in NVS instead of secrets.h: the CLI writes it once, so the
// password never has to sit in a repo file, and a re-flash does not need a rebuild. Login order
// is NVS first, secrets.h second. Stored as plain strings in namespace "haier" (see the caveat
// in haier_token.c) - this is a locked-down home device, not a multi-tenant service.
bool haier_token_set_account(const char *user, const char *pass);  // both required
bool haier_account_get(char *user, size_t cap, bool *has_pass);    // password never returned
void haier_account_clear(void);                                    // forget user+pass only

// Token events -> EVT_HR_TOKEN. State machine details in haier_token.c.
// Milestone M3 CLI: haier login / haier refresh / haier dump / haier selftest.

#ifdef __cplusplus
}
#endif
