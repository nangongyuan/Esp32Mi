# -*- coding: utf-8 -*-
"""PC 侧登录复现：把 src/secrets.h 里的账号读出来，按 banto6 的签名直接打海尔登录接口。

用途：固件登录失败时先判断"是账号/协议的问题，还是板上代码的问题"。
账号只在本进程内从 secrets.h 读取，不打印、不落盘。

    python tools/haier_login_test.py
"""
import json
import re
import sys
import urllib.request

sys.path.insert(0, __file__.rsplit('\\', 1)[0])
from haier_sign_ref import common_headers, urlparse_path  # noqa: E402

LOGIN = 'https://zj.haier.net/api-gw/oauthserver/account/v1/login'
APPID = 'MB-SHEZJAPPWXXCX-0000'
APPKEY = '79ce99cc7f9804663939676031b8a427'


def read_secrets(path='src/secrets.h'):
    txt = open(path, encoding='utf-8').read()
    u = re.search(r'#define\s+HAIER_USER\s+"([^"]*)"', txt)
    p = re.search(r'#define\s+HAIER_PASS\s+"([^"]*)"', txt)
    return (u.group(1) if u else '', p.group(1) if p else '')


def main():
    user, pw = read_secrets()
    if not user or not pw:
        sys.exit('secrets.h has no HAIER_USER/HAIER_PASS')
    print('account:', user, '(password len %d)' % len(pw))

    body = json.dumps({'username': user, 'password': pw}, ensure_ascii=False)
    hdrs = common_headers('', 'esp32mi-pctest', APPID, APPKEY, LOGIN, body)
    hdrs['Content-Type'] = 'application/json'

    req = urllib.request.Request(LOGIN, data=body.encode('utf-8'), headers=hdrs, method='POST')
    try:
        with urllib.request.urlopen(req, timeout=20) as r:
            raw = r.read().decode('utf-8', 'replace')
            print('HTTP', r.status)
    except urllib.error.HTTPError as e:
        raw = e.read().decode('utf-8', 'replace')
        print('HTTP', e.code)
    except Exception as e:
        sys.exit('transport: %r' % (e,))

    try:
        doc = json.loads(raw)
    except ValueError:
        print('non-json:', raw[:300])
        return
    print('retCode =', doc.get('retCode'), '| retInfo =', doc.get('retInfo'))
    data = doc.get('data') or {}
    ti = data.get('tokenInfo') or {}
    if ti.get('accountToken'):
        print('accountToken len', len(ti['accountToken']), 'expiresIn', ti.get('expiresIn'))
    else:
        print('payload:', json.dumps(doc, ensure_ascii=False)[:400])


if __name__ == '__main__':
    main()
