#!/usr/bin/env python3
# Network diagnostic launcher: unchanged PlatformIO and project; finite read timeouts.
import faulthandler,sys
faulthandler.dump_traceback_later(45,repeat=True)
import platformio.http
platformio.http.__default_requests_timeout__=(10,30)
# Connectivity probe uses the official registry already observed returning 200.
# No endpoint auth or artifact integrity check is disabled.
platformio.http.__check_internet_hosts__=("api.registry.platformio.org",)
_original=platformio.http.HTTPSession.request
def request(self,method,url,*args,**kwargs):
    print('[pio-http]',method,url,flush=True)
    return _original(self,method,url,*args,**kwargs)
platformio.http.HTTPSession.request=request
from platformio.__main__ import main
main()
