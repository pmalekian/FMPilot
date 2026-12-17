"""FM Pilot: sign in to Rivian from the comma (email + password, then the one-time code Rivian sends).

Only the resulting user session token is kept (rivian_navd.save_session); the password and code are never stored or logged.
The GraphQL operations, headers and the loginWithOTP -> loginWithOTPV2 fallback follow rivian-python-client 2.9.1
(bretterer, MIT): https://github.com/bretterer/rivian-python-client
"""
import uuid

import requests

GATEWAY = "https://rivian.com/api/gql/gateway/graphql"
HEADERS = {
  "User-Agent": "RivianApp/707 CFNetwork/1237 Darwin/20.4.0",
  "Accept": "application/json",
  "Content-Type": "application/json",
  "Apollographql-Client-Name": "com.rivian.ios.consumer-apollo-ios",
}
_CHANNEL = " ".join(("{ __typename ... on MfaEmailChannel { mfaId email } ... on MfaPhoneChannel { mfaId phone }",
                     "... on MfaAuthenticatorChannel { mfaId nickname } }"))
CSRF = "mutation CreateCSRFToken { createCsrfToken { __typename csrfToken appSessionToken } }"
LOGIN = " ".join(("mutation Login($email: String!, $password: String!) { login(email: $email, password: $password) { __typename",
                  "... on MobileLoginResponse { userSessionToken }",
                  f"... on MobileMFALoginResponse {{ otpToken targetChannel {_CHANNEL} }} }} }}"))
OTP_FIELDS = ("loginWithOTP", "loginWithOTPV2")
OTP = " ".join(("mutation LoginWithOTP($email: String!, $otpCode: String!, $otpToken: String!) {",
                "{field}(email: $email, otpCode: $otpCode, otpToken: $otpToken) { __typename ... on MobileLoginResponse { userSessionToken } } }"))
RESEND = "mutation ResendOTPCode($otpToken: String!, $mfaId: String) { resendOTPCode(otpToken: $otpToken, mfaId: $mfaId) { success otpToken } }"
USER = "query getUserInfo { currentUser { __typename id vehicles { id name vehicle { modelYear model } } } }"
TIMEOUT_S = 20


class LoginError(Exception):
  """A message that is safe to show the person signing in (never contains what they typed)."""


class SchemaError(Exception):
  pass


def _masked(target: dict | None) -> str:
  """Where Rivian sent the code, as Rivian shows it (it masks the address itself)."""
  t = target or {}
  if t.get("__typename") == "MfaAuthenticatorChannel":
    return "your authenticator app" + (f" ({t['nickname']})" if t.get("nickname") else "")
  return t.get("email") or t.get("phone") or ""


class RivianLogin:
  def __init__(self, session: requests.Session | None = None):
    self.http = session or requests.Session()
    self.csrf = ""
    self.app_session = ""
    self.email = ""
    self.otp_token = ""
    self.mfa_id: str | None = None
    self.otp_target = ""
    self.user_session = ""

  def _post(self, op: str, query: str, variables: dict | None, user_session: bool = False) -> dict:
    headers = dict(HEADERS, **{"dc-cid": f"m-ios-{uuid.uuid4()}"})
    if self.csrf:
      headers["Csrf-Token"] = self.csrf
    if self.app_session:
      headers["A-Sess"] = self.app_session
    if user_session and self.user_session:
      headers["U-Sess"] = self.user_session
    try:
      r = self.http.post(GATEWAY, json={"operationName": op, "query": query, "variables": variables}, headers=headers, timeout=TIMEOUT_S)
    except requests.RequestException as e:
      raise LoginError(f"Couldn't reach Rivian ({type(e).__name__}). Is the comma online?") from None
    try:
      body = r.json()
    except ValueError:
      raise LoginError(f"Rivian answered with HTTP {r.status_code}") from None
    errors = body.get("errors") or []
    if errors:
      codes = {str((e.get("extensions") or {}).get("code", "")) for e in errors}
      if "GRAPHQL_VALIDATION_FAILED" in codes:
        raise SchemaError(op)
      if codes & {"BAD_CURRENT_PASSWORD", "UNAUTHENTICATED", "BAD_USER_INPUT", "INVALID_CREDENTIALS"}:
        raise LoginError("Rivian didn't accept that" + (" code" if op == "LoginWithOTP" else " email or password"))
      if "SESSION_MANAGER_ERROR" in codes:
        raise LoginError("Rivian has locked sign-in for a while after too many tries; wait and try again")
      if "RATE_LIMIT" in codes or r.status_code == 429:
        raise LoginError("Rivian says too many attempts; wait a few minutes")
      msg = str(errors[0].get("message") or "error")[:120]
      raise LoginError(f"Rivian: {msg}")
    return body.get("data") or {}

  def start(self, email: str, password: str) -> str:
    """Returns "done" (signed in) or "otp" (a code was sent; see otp_target)."""
    self.email = email.strip()
    try:
      d = self._post("CreateCSRFToken", CSRF, None).get("createCsrfToken") or {}
      self.csrf, self.app_session = d.get("csrfToken") or "", d.get("appSessionToken") or ""
    except SchemaError:
      self.csrf = self.app_session = ""  # newer Rivian apps sign in without one
    login = self._post("Login", LOGIN, {"email": self.email, "password": password}).get("login") or {}
    if login.get("otpToken"):
      self.otp_token = login["otpToken"]
      self.otp_target = _masked(login.get("targetChannel"))
      self.mfa_id = (login.get("targetChannel") or {}).get("mfaId")
      return "otp"
    self._take_session(login)
    return "done"

  def verify(self, code: str) -> None:
    if not self.otp_token:
      raise LoginError("Start again: enter your email and password first")
    code = "".join(ch for ch in code if ch.isdigit())
    for field in OTP_FIELDS:
      try:
        d = self._post("LoginWithOTP", OTP.replace("{field}", field), {"email": self.email, "otpCode": code, "otpToken": self.otp_token})
      except SchemaError:
        if field == OTP_FIELDS[-1]:
          raise LoginError("Rivian changed its sign-in; this FM Pilot build needs an update") from None
        continue
      self._take_session(d.get(field))
      return

  def resend(self) -> None:
    if not self.otp_token:
      raise LoginError("Start again: enter your email and password first")
    d = self._post("ResendOTPCode", RESEND, {"otpToken": self.otp_token, "mfaId": self.mfa_id}).get("resendOTPCode") or {}
    if not d.get("success"):
      raise LoginError("Rivian didn't send a new code")
    self.otp_token = d.get("otpToken") or self.otp_token

  def _take_session(self, data: dict | None) -> None:
    token = (data or {}).get("userSessionToken")
    if not token:
      raise LoginError("Rivian's answer had no session; try again")
    self.user_session = token
    self.otp_token = ""

  def vehicles(self) -> list[dict]:
    """[{id, name}] for the vehicles on this account."""
    user = self._post("getUserInfo", USER, None, user_session=True).get("currentUser") or {}
    out = []
    for v in user.get("vehicles") or []:
      info = v.get("vehicle") or {}
      label = v.get("name") or " ".join(str(x) for x in (info.get("modelYear"), info.get("model")) if x) or "Rivian"
      if v.get("id"):
        out.append({"id": v["id"], "name": label})
    return out
