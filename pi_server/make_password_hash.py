#!/usr/bin/env python3
"""Create the value for SAHARA_PASSWORD_HASH.   usage: python3 make_password_hash.py"""
import getpass
import sys

from auth import hash_password

pw = getpass.getpass("New operator password (min 10 chars): ")
if len(pw) < 10:
    sys.exit("too short")
if pw != getpass.getpass("Repeat: "):
    sys.exit("passwords do not match")
print("\nPut this line in your .env file (NOT in git):\n")
print("SAHARA_PASSWORD_HASH='" + hash_password(pw) + "'")   # single quotes: the hash contains $
