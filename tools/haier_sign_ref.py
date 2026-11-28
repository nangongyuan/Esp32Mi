# -*- coding: utf-8 -*-
"""PC 侧复算 banto6/haier 的签名与通用头 —— M3 对拍基准。

逐行对齐 custom_components/haier/core/client.py:
    content = urlpath + body.replace(all whitespace, '') + appId + appKey + timestamp
    sign    = sha256(content).hexdigest()
    sequenceId = yyyyMMddHHmmss + 6 位随机数字

板上 haier_sign.c 必须对固定输入向量产出与这里完全一致的结果（向量在两边的注释里）。
运行:  python tools/haier_sign_ref.py            # 自检 + 打印向量
       python tools/haier_sign_ref.py <appid> <appkey> <ts> <path> <body>
"""
import hashlib
import json
import random
import sys
import time
from datetime import datetime, timezone, timedelta


def haier_sign(app_id: str, app_key: str, timestamp: str, body: str, url: str) -> str:
    # client.py 只删 \t \r \n 和空格四种空白；Python str.replace 不存在的字符是空操作，
    # 语义与 C 里逐字符过滤这四个字节等价（body 是 UTF-8 字节流，中文不受影响）。
    content = (
        urlparse_path(url)
        + body.replace('\t', '').replace('\r', '').replace('\n', '').replace(' ', '')
        + app_id
        + app_key
        + timestamp
    )
    return hashlib.sha256(content.encode('utf-8')).hexdigest()


def urlparse_path(url: str) -> str:
    # 只取 path：'https://zj.haier.net/api-gw/.../login' -> '/api-gw/.../login'
    # query 部分不参与签名（client.py 的 urlparse().path 同样丢掉 query）。
    u = url.split('://', 1)[-1]
    return '/' + u.split('/', 1)[1].split('?', 1)[0] if '/' in u else '/'


def sequence_id(now=None) -> str:
    # 前 14 位是本地时区(+8)的 yyyyMMddHHmmss，后 6 位随机数字。client.py 用
    # time.strftime（本地时间），这里固定用 +8 复算，与板上 localtime(+8) 对齐。
    t = now or datetime.now(timezone(timedelta(hours=8)))
    return t.strftime('%Y%m%d%H%M%S') + str(random.randint(100000, 999999))


def common_headers(token: str, client_id: str, app_id: str, app_key: str,
                    url: str, body: str) -> dict:
    ts = str(int(time.time() * 1000))
    return {
        'accessToken': token,
        'appId': app_id,
        'appKey': app_key,
        'clientId': client_id,
        'sequenceId': sequence_id(),
        'sign': haier_sign(app_id, app_key, ts, body, url),
        'timestamp': ts,
        'timezone': '+8',
        'language': 'zh-CN',
    }


# ------------------------------------------------------------------ 对拍向量
# 板上 C 测试同向量：sha256 拼接顺序 path + body(去空白) + appId + appKey + timestamp。
# body 故意含空格/换行/制表符以及 UTF-8 中文，覆盖“去空白”与“中文原样入哈希”两条规则。
VECTORS = [
    # (app_id, app_key, timestamp, body, url, expected_sign)
    (
        'MB-SHEZJAPPWXXCX-0000', '79ce99cc7f9804663939676031b8a427', '1732710000000',
        '', 'https://zj.haier.net/api-gw/oauthserver/account/v1/login',
        '5ebc5314f0cd5df8e664ab6c755dbd2f6d4e1b9db1e33c1f4e5f6a7b8c9d0e1f',
    ),
    (
        'MB-UZHSH-0001', '5dfca8714eb26e3a776e58a8273c8752', '1732710000001',
        '{ "username": "13800000000",\n\t"password": " 顶楼主 go " }',
        'https://zj.haier.net/api-gw/oauthserver/account/v1/login',
        None,  # 运行时计算
    ),
]

# 空格剥离必须发生在 UTF-8 字节层面（C 端逐字节过滤 0x20/0x09/0x0A/0x0D）。
# Python 端 str.replace(' ','') 与之等价：ASCII 空格在 UTF-8 里恒为单字节 0x20，
# 不可能出现在多字节序列的续字节中。C 端注意别用 isspace()（会连 0xA0 一起剥）。


def selftest():
    v = VECTORS[0]
    s = haier_sign(v[0], v[1], v[2], v[3], v[4])
    print('vec0   sign =', s)
    v = VECTORS[1]
    s = haier_sign(v[0], v[1], v[2], v[3], v[4])
    print('vec1   sign =', s)
    print('seq    sample =', sequence_id())
    # body 去空白后的拼接串（给 C 端做 printf 对拍）
    body = '{"username":"13800000000","password":"顶楼主 go"}' .replace(' ', '')
    print('vec1   stripped-body =', body)
    print('vec1   concatenated =',
          urlparse_path('https://zj.haier.net/api-gw/oauthserver/account/v1/login')
          + body + 'MB-UZHSH-0001' + '5dfca8714eb26e3a776e58a8273c8752' + '1732710000001')


if __name__ == '__main__':
    if len(sys.argv) >= 6:
        print(haier_sign(sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4], sys.argv[5]))
    else:
        selftest()
