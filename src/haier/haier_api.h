// 海尔智家 cloud protocol constants, ported from banto6/haier (custom_components/haier/core/
// client.py). Everything here is a wire fact, not a tuning knob - timing knobs live in config.h.
//
// appSource: the appId/appKey pair *must* match the client that issued the token, because the
// refresh_token is bound to it (a wxapp token refreshed with the app key returns 43005). The
// default here is the 微信小程序 pair: login over that channel is plain JSON + sign with no
// captcha unless the account is flagged, which matches what this firmware needs. The App pair
// is kept only so a dump/debug session can talk to the other channel deliberately.
#pragma once

// --- app channels -----------------------------------------------------------
#define HAIER_APP_SOURCE_WXAPP "wxapp"
#define HAIER_APP_SOURCE_APP "app"

// 微信小程序 (default login channel for this firmware)
#define HAIER_APPID_WXAPP "MB-SHEZJAPPWXXCX-0000"
#define HAIER_APPKEY_WXAPP "79ce99cc7f9804663939676031b8a427"

// App (only used when a token was issued by the App; see haier_token.c)
#define HAIER_APPID_APP "MB-UZHSH-0001"
#define HAIER_APPKEY_APP "5dfca8714eb26e3a776e58a8273c8752"

// --- endpoints (all HTTPS) --------------------------------------------------
#define HAIER_LOGIN_URL "https://zj.haier.net/api-gw/oauthserver/account/v1/login"
#define HAIER_REFRESH_URL "https://zj.haier.net/api-gw/oauthserver/account/v1/refreshToken"
#define HAIER_DEVICES_URL "https://uws.haier.net/uds/v1/protected/deviceinfos"
#define HAIER_MODEL_URL "https://uws.haier.net/shadow/v1/devdigitalmodels"
#define HAIER_GW_URL "https://uws.haier.net/gmsWS/wsag/assign"  // WSS gateway assignment (M4)

// --- header values ----------------------------------------------------------
#define HAIER_UA "Mozilla/5.0 (Linux; Android 13) AppleWebKit/537.36 (KHTML, like Gecko) " \
                 "Chrome/118.0.0.0 Mobile Safari/537.36"
#define HAIER_TZ "+8"
#define HAIER_LANG "zh-CN"
#define HAIER_CONTENT_TYPE "application/json"

// sign = sha256hex( urlpath + body-with-whitespace-stripped + appId + appKey + timestamp )
// The strip set is exactly: 0x20 ' ', 0x09 '\t', 0x0A '\n', 0x0D '\r'. Not isspace() - that
// would eat bytes inside multi-byte UTF-8 sequences and break Chinese passwords.
#define HAIER_SIGN_STRIP_BYTES " \t\n\r"
