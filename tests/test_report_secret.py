# Copyright 2026 514 LLC d/b/a OpenGlow
# Written by Scott Wiederhold
# https://community.openglow.org
# SPDX-License-Identifier:    MIT
"""The cooling report channel is the running controller's alone: the
supervisor hands the controller a secret at its spawn, and every report
carries it. What is read once leaves the environment, so nothing the
client starts inherits it; a value that is not 32 hex digits is never put
in a header. A report goes to forgectrl on this host whatever proxy the
environment names.
"""
import os
import sys
import types
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(os.path.dirname(ROOT), 'Glowforge-Utilities'))

_pkg = types.ModuleType('gfhardware')
_pkg.__path__ = [os.path.join(ROOT, 'gfhardware')]
sys.modules.setdefault('gfhardware', _pkg)

from gfhardware import coolsvc  # noqa: E402
from gfhardware.coolsvc import CoolingService  # noqa: E402

SECRET = '0123456789abcdef0123456789abcdef'


class ReportSecretTests(unittest.TestCase):
    def setUp(self):
        self.sent = []

        def fake_open(req, timeout=None):
            self.sent.append(req)
            return mock.MagicMock()
        self.patcher = mock.patch.object(coolsvc._DIRECT, 'open', fake_open)
        self.patcher.start()
        self.addCleanup(self.patcher.stop)
        self.addCleanup(os.environ.pop, 'GF_REPORT_SECRET', None)

    def headers(self):
        return [{k.lower(): v for k, v in r.header_items()} for r in self.sent]

    def test_every_report_carries_the_secret(self):
        os.environ['GF_REPORT_SECRET'] = SECRET
        svc = CoolingService()
        svc.set_mode('run')
        svc.set_armed(True)
        svc.report()
        self.assertEqual(len(self.sent), 3)
        for h in self.headers():
            self.assertEqual(h.get('x-forgefirm-report'), SECRET)

    def test_the_secret_leaves_the_environment_once_read(self):
        os.environ['GF_REPORT_SECRET'] = SECRET
        CoolingService()
        self.assertNotIn('GF_REPORT_SECRET', os.environ)

    def test_no_secret_no_header(self):
        os.environ.pop('GF_REPORT_SECRET', None)
        svc = CoolingService()
        svc.report()
        self.assertNotIn('x-forgefirm-report', self.headers()[0])

    def test_a_value_that_is_not_32_hex_digits_is_never_a_header(self):
        for bad in ('short', SECRET[:-1] + 'G', SECRET + '0', SECRET[:-1] + '\n', SECRET.upper(),
                    SECRET[:16] + '\r\nX-Evil: 1'):
            self.sent.clear()
            os.environ['GF_REPORT_SECRET'] = bad
            svc = CoolingService()
            svc.report()
            h = self.headers()[0]
            self.assertNotIn('x-forgefirm-report', h, repr(bad))
            self.assertNotIn('x-evil', h, repr(bad))
            self.assertNotIn('GF_REPORT_SECRET', os.environ)


class ReportRouteTests(unittest.TestCase):
    def test_a_report_goes_to_forgectrl_whatever_proxy_the_environment_names(self):
        import http.server
        import threading
        got = []

        class Forgectrl(http.server.BaseHTTPRequestHandler):
            def do_POST(self):
                got.append(self.path)
                self.send_response(200)
                self.send_header('Content-Length', '0')
                self.end_headers()

            def log_message(self, *a):
                pass
        srv = http.server.HTTPServer(('127.0.0.1', 0), Forgectrl)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.addCleanup(srv.server_close)
        self.addCleanup(srv.shutdown)
        import importlib
        from urllib import request as urlreq
        dead = 'http://127.0.0.1:9'     # nothing answers there
        # The proxy is in the environment from the client's start: the
        # module is loaded under it, and urllib's own opener made fresh.
        with mock.patch.dict(os.environ, {'FORGECTRL_PORT': str(srv.server_port), 'http_proxy': dead,
                                          'HTTP_PROXY': dead, 'no_proxy': '', 'NO_PROXY': ''}):
            os.environ.pop('GF_REPORT_SECRET', None)
            urlreq.install_opener(None)
            importlib.reload(coolsvc).CoolingService().report()
        urlreq.install_opener(None)
        self.assertEqual(len(got), 1)
        self.assertTrue(got[0].startswith('/cool/state?'))


if __name__ == '__main__':
    unittest.main()
