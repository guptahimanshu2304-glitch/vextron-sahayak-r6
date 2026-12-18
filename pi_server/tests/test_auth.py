import os, sys, time, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import auth


class AuthUnit(unittest.TestCase):
    def setUp(self):
        self.a = auth.Auth("operator", auth.hash_password("correct-horse-battery", iterations=1000), 1.0)

    def test_hash_roundtrip_and_format(self):
        h = auth.hash_password("s3cret-pass", iterations=1000)
        self.assertTrue(h.startswith("pbkdf2_sha256$1000$"))
        self.assertTrue(auth.verify_password("s3cret-pass", h))
        self.assertFalse(auth.verify_password("s3cret-pasz", h))
        self.assertNotEqual(h, auth.hash_password("s3cret-pass", iterations=1000))   # random salt
        for bad in ("", "x", "md5$1$a$b", "pbkdf2_sha256$x$y$z"):
            self.assertFalse(auth.verify_password("s3cret-pass", bad))

    def test_login_and_session(self):
        ok, _ = self.a.check_login("operator", "correct-horse-battery", "1.1.1.1")
        self.assertTrue(ok)
        sid = self.a.new_session()
        self.assertTrue(self.a.valid(sid))
        self.assertFalse(self.a.valid("nope"))
        self.assertFalse(self.a.valid(None))
        self.a.destroy(sid)
        self.assertFalse(self.a.valid(sid))

    def test_wrong_user_or_password(self):
        self.assertFalse(self.a.check_login("operator", "x", "2.2.2.2")[0])
        self.assertFalse(self.a.check_login("admin", "correct-horse-battery", "2.2.2.2")[0])

    def test_session_expiry(self):
        t = time.time()
        sid = self.a.new_session(now=t)
        self.assertTrue(self.a.valid(sid, now=t + 3599))
        self.assertFalse(self.a.valid(sid, now=t + 3601))

    def test_lockout_and_recovery(self):
        t = 1000.0
        for i in range(auth.MAX_FAILS - 1):
            self.assertEqual(self.a.check_login("operator", "bad", "3.3.3.3", now=t + i), (False, 0))
        ok, wait = self.a.check_login("operator", "bad", "3.3.3.3", now=t + 10)
        self.assertEqual((ok, wait), (False, auth.LOCK_S))
        # even the right password is refused while locked
        self.assertFalse(self.a.check_login("operator", "correct-horse-battery", "3.3.3.3", now=t + 20)[0])
        # another IP is unaffected
        self.assertTrue(self.a.check_login("operator", "correct-horse-battery", "4.4.4.4", now=t + 20)[0])
        # after the lock, the right password works again
        self.assertTrue(self.a.check_login("operator", "correct-horse-battery", "3.3.3.3", now=t + 10 + auth.LOCK_S + 1)[0])

    def test_cookie_flags(self):
        h = self.a.cookie_header("abc")
        for f in ("HttpOnly", "SameSite=Strict", "Path=/"):
            self.assertIn(f, h)
        self.assertNotIn("Secure", h)
        sec = auth.Auth("u", self.a.password_hash, 1.0, cookie_secure=True)
        self.assertIn("Secure", sec.cookie_header("abc"))

    def test_from_env(self):
        with self.assertRaises(SystemExit):
            auth.from_env({})                                   # no credentials -> refuse to start
        with self.assertRaises(SystemExit):
            auth.from_env({"SAHARA_PASSWORD": "short"})
        with self.assertRaises(SystemExit):
            auth.from_env({"SAHARA_PASSWORD_HASH": "plaintext"})
        self.assertIsNone(auth.from_env({"SAHARA_AUTH": "off"}))
        a = auth.from_env({"SAHARA_PASSWORD": "longenough123", "SAHARA_USER": "sahara"})
        self.assertEqual(a.user, "sahara")


if __name__ == "__main__":
    unittest.main(verbosity=2)
