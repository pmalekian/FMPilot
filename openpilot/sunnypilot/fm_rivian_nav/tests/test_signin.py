"""FM Pilot: Rivian sign-in by QR code (signin_server.py, rivian_login.py)."""
import base64
import http.client
import json
import os
import unittest
from unittest.mock import patch

from openpilot.sunnypilot.fm_rivian_nav import signin_server as ss
from openpilot.sunnypilot.fm_rivian_nav.rivian_login import LoginError, RivianLogin


class FakeLogin:
  def __init__(self):
    self.otp_token = ""
    self.otp_target = ""
    self.user_session = ""
    self.calls = []

  def start(self, email, password):
    self.calls.append(("start", email))
    if password != "right":
      raise LoginError("Rivian didn't accept that email or password")
    self.otp_token, self.otp_target = "T", "f***@example.com"
    return "otp"

  def verify(self, code):
    self.calls.append(("verify", code))
    if code != "123456":
      raise LoginError("Rivian didn't accept that code")
    self.user_session, self.otp_token = "SESSION", ""

  def resend(self):
    self.calls.append(("resend",))

  def vehicles(self):
    return [{"id": "V1", "name": "R1S"}]


class TestSeal(unittest.TestCase):
  def test_round_trip_and_wrong_key(self):
    k = os.urandom(32)
    box = ss.seal(k, {"a": "é"}, ss.AAD_UP)
    self.assertEqual(ss.unseal(k, box)[1], {"a": "é"})
    with self.assertRaises(ValueError):
      ss.unseal(os.urandom(32), box)
    with self.assertRaises(ValueError):
      ss.unseal(k, ss.seal(k, {"a": 1}, ss.AAD_DOWN))  # an answer can't be sent back as a request
    with self.assertRaises(ValueError):
      ss.unseal(k, {"n": "x"})


class TestServer(unittest.TestCase):
  def setUp(self):
    self.saved = {}
    self.login = FakeLogin()
    self.srv = ss.RivianSignInServer(port=0, flow_factory=lambda: ss.SignInFlow(self.login, save=lambda u, v: self.saved.update(u=u, v=v)))
    self.assertTrue(self.srv.start("127.0.0.1"))
    self.addCleanup(self.srv.stop)

  def http(self, method, path, body=None):
    c = http.client.HTTPConnection("127.0.0.1", self.srv._port, timeout=5)
    c.request(method, path, body=body, headers={"Content-Type": "application/json"} if body else {})
    r = c.getresponse()
    out = r.status, dict(r.getheaders()), r.read()
    c.close()
    return out

  def step(self, msg, key=None):
    status, _, body = self.http("POST", "/api", json.dumps(ss.seal(key or self.srv.key, msg, ss.AAD_UP)))
    if status != 200:
      return status, None
    return status, ss.unseal(self.srv.key, json.loads(body), ss.AAD_DOWN)[1]

  def test_url_carries_key_after_hash(self):
    url = self.srv.url
    self.assertTrue(url.startswith(f"http://127.0.0.1:{self.srv._port}/#k="))
    k = url.split("#k=")[1]
    self.assertEqual(base64.urlsafe_b64decode(k + "="), self.srv.key)

  def test_page(self):
    status, headers, body = self.http("GET", "/")
    self.assertEqual(status, 200)
    self.assertIn(b"Rivian sign-in", body)
    self.assertIn("connect-src 'self'", headers["Content-Security-Policy"])
    self.assertEqual(headers["Cache-Control"], "no-store")
    self.assertEqual(self.http("GET", "/etc/passwd")[0], 404)

  def test_full_sign_in(self):
    self.assertEqual(self.step({"step": "login", "email": "a@b.c", "password": "wrong"})[1]["error"],
                     "Rivian didn't accept that email or password")
    r = self.step({"step": "login", "email": "a@b.c", "password": "right"})[1]
    self.assertEqual((r["state"], r["target"]), ("otp", "f***@example.com"))
    r = self.step({"step": "otp", "code": "000000"})[1]
    self.assertEqual((r["state"], r["error"]), ("otp", "Rivian didn't accept that code"))
    self.assertEqual(self.step({"step": "resend"})[1]["info"], "Rivian sent a new code")
    r = self.step({"step": "otp", "code": "123 456"})[1]
    self.assertEqual(r, {"state": "done", "vehicle": "R1S"})
    self.assertEqual(self.saved, {"u": "SESSION", "v": "V1"})
    self.assertTrue(self.srv.done)
    self.assertEqual(self.srv.status, "signed in")

  def test_wrong_key_replay_and_lockout(self):
    self.assertEqual(self.step({"step": "login"}, key=os.urandom(32))[0], 403)
    body = json.dumps(ss.seal(self.srv.key, {"step": "login", "email": "a", "password": "right"}, ss.AAD_UP))
    self.assertEqual(self.http("POST", "/api", body)[0], 200)
    self.assertEqual(self.http("POST", "/api", body)[0], 403)  # the same request again
    self.assertEqual(self.login.calls, [("start", "a")])
    self.assertEqual(self.srv.bad, 2)
    for _ in range(ss.MAX_BAD_REQUESTS):
      self.http("POST", "/api", b'{"n": "AAAAAAAAAAAAAAAA", "c": "AAAA"}')
    self.assertTrue(self.srv.expired)
    self.assertEqual(self.step({"step": "login"})[0], 403)  # closed even for the right key

  def test_window_closes(self):
    with patch.object(ss.time, "monotonic", return_value=self.srv.started + ss.SIGNIN_WINDOW_S + 1):
      self.assertTrue(self.srv.expired)
      self.assertEqual(self.step({"step": "login"})[0], 403)

  def test_oversized_body(self):
    self.assertEqual(self.http("POST", "/api", b"x" * (ss.MAX_BODY + 1))[0], 413)

  def test_new_key_each_start(self):
    k1 = self.srv.key
    self.srv.stop()
    self.assertEqual(self.srv.key, b"")
    self.srv.start("127.0.0.1")
    self.assertNotEqual(self.srv.key, k1)


class TestFlow(unittest.TestCase):
  def test_vehicle_choice(self):
    login = FakeLogin()
    login.vehicles = lambda: [{"id": "V1", "name": "R1S"}, {"id": "V2", "name": "R1T"}]
    saved = {}
    f = ss.SignInFlow(login, save=lambda u, v: saved.update(u=u, v=v))
    f.handle({"step": "login", "email": "a", "password": "right"})
    r = f.handle({"step": "otp", "code": "123456"})
    self.assertEqual(r["state"], "vehicle")
    self.assertEqual(f.handle({"step": "vehicle", "id": "nope"})["error"], "Pick one of these")
    self.assertEqual(f.handle({"step": "vehicle", "id": "V2"}), {"state": "done", "vehicle": "R1T"})
    self.assertEqual(saved, {"u": "SESSION", "v": "V2"})


class FakeResp:
  def __init__(self, body, status=200):
    self.body, self.status_code = body, status

  def json(self):
    return self.body


class FakeHttp:
  def __init__(self, answers):
    self.answers = answers
    self.sent = []

  def post(self, url, json=None, headers=None, timeout=None):
    self.sent.append((json["operationName"], json["query"], json["variables"], headers))
    return FakeResp(self.answers.pop(0))


class TestRivianLogin(unittest.TestCase):
  def test_mfa_then_otp_v2_fallback(self):
    h = FakeHttp([
      {"data": {"createCsrfToken": {"csrfToken": "C", "appSessionToken": "A"}}},
      {"data": {"login": {"otpToken": "O", "targetChannel": {"__typename": "MfaEmailChannel", "mfaId": "M", "email": "f***@x.com"}}}},
      {"errors": [{"message": "no field", "extensions": {"code": "GRAPHQL_VALIDATION_FAILED"}}]},
      {"data": {"loginWithOTPV2": {"userSessionToken": "U"}}},
      {"data": {"currentUser": {"vehicles": [{"id": "V", "name": "", "vehicle": {"modelYear": 2022, "model": "R1S"}}]}}},
    ])
    L = RivianLogin(h)
    self.assertEqual(L.start(" a@b.c ", "pw"), "otp")
    self.assertEqual((L.otp_target, L.mfa_id), ("f***@x.com", "M"))
    L.verify("123456")
    self.assertEqual(L.user_session, "U")
    self.assertEqual(L.vehicles(), [{"id": "V", "name": "2022 R1S"}])
    ops = [s[0] for s in h.sent]
    self.assertEqual(ops, ["CreateCSRFToken", "Login", "LoginWithOTP", "LoginWithOTP", "getUserInfo"])
    self.assertIn("loginWithOTPV2", h.sent[3][1])
    self.assertEqual(h.sent[1][2], {"email": "a@b.c", "password": "pw"})
    self.assertEqual((h.sent[1][3]["Csrf-Token"], h.sent[1][3]["A-Sess"]), ("C", "A"))
    self.assertNotIn("U-Sess", h.sent[1][3])
    self.assertEqual(h.sent[4][3]["U-Sess"], "U")

  def test_no_csrf_and_no_mfa(self):
    h = FakeHttp([
      {"errors": [{"extensions": {"code": "GRAPHQL_VALIDATION_FAILED"}}]},
      {"data": {"login": {"userSessionToken": "U"}}},
    ])
    L = RivianLogin(h)
    self.assertEqual(L.start("a", "pw"), "done")
    self.assertEqual(L.user_session, "U")
    self.assertNotIn("Csrf-Token", h.sent[1][3])

  def test_errors_never_echo_input(self):
    for code, want in (("BAD_CURRENT_PASSWORD", "email or password"), ("SESSION_MANAGER_ERROR", "locked"), ("RATE_LIMIT", "too many")):
      h = FakeHttp([{"data": {}}, {"errors": [{"message": "secret-pw rejected", "extensions": {"code": code}}]}])
      with self.assertRaises(LoginError) as e:
        RivianLogin(h).start("a", "secret-pw")
      self.assertIn(want, str(e.exception))
      self.assertNotIn("secret-pw", str(e.exception))

  def test_authenticator_target(self):
    h = FakeHttp([{"data": {}}, {"data": {"login": {"otpToken": "O", "targetChannel": {"__typename": "MfaAuthenticatorChannel",
                                                                                     "mfaId": "M", "nickname": "phone"}}}}])
    L = RivianLogin(h)
    L.start("a", "pw")
    self.assertEqual(L.otp_target, "your authenticator app (phone)")


if __name__ == "__main__":
  unittest.main()
