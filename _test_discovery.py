"""Regression tests for patient capability discovery (v2.x).

Uses the actual I87 response captured live from the WTIU on 2026-12-21:
  I87:05;MD SW1200 #1938 ;<64 hex bytes>;00 okay
"""
import os, sys, json, tempfile, threading, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lionel_mth_bridge as B

PASS = []
def check(name, cond):
    PASS.append((name, cond))
    print(('PASS' if cond else 'FAIL'), name)

def make_bridge():
    b = B.LionelMTHBridge.__new__(B.LionelMTHBridge)
    b.mth_lock = threading.Lock()
    b.mth_connected = True
    b.mth_socket = None
    b._last_selected_engine = None
    b.engine_capabilities = {}
    b.engine_names = {}
    b.engine_data_lock = threading.Lock()
    b.discovered_mth_engines = {'85': 86, '86': 87}
    b.protowhistle_capable = {}
    return b

REAL_CAPS_HEX = ",".join(
    ["FF"] * 32 + ["00"] * 10 +
    ["02","60","BF","40","00","00","00","00","00","02","CE","38","78",
     "00","0F","FC","00","00","00","00","00","63"])
REAL_RESPONSE = f"I87:05;MD SW1200 #1938 ;{REAL_CAPS_HEX};00 okay\r\n->".encode("latin-1")

class FakeSocket:
    def __init__(self, responses):
        self.responses = list(responses)
        self.sent = []
    def setblocking(self, _): pass
    def settimeout(self, _): pass
    def send(self, data): self.sent.append(bytes(data))
    def recv(self, _n):
        if self.responses: return self.responses.pop(0)
        raise TimeoutError()

# ---------- parse of the real captured I87 response ----------
b = make_bridge()
b.mth_socket = FakeSocket([b"y87 okay\r\n->", REAL_RESPONSE])
name = b.query_engine_capabilities(87)
check('real I87 parses name', name == 'MD SW1200 #1938')
caps = b.engine_capabilities.get(87, {})
check('type byte 0x05 diesel', caps.get('type') == 0x05 and caps.get('is_diesel') is True and caps.get('is_steam') is False)
check('protowhistle False for byte51=0x02', caps.get('protowhistle') is False)
check('engine_names updated', b.engine_names.get('87') == 'MD SW1200 #1938')
check('protowhistle_capable set for lionel 86', b.protowhistle_capable.get(86) is False)
check('y-select preceded query', b.mth_socket.sent[0] == b'y87\r\n' and b.mth_socket.sent[1] == b'I87\r\n')

# ---------- cache: known engine is not re-queried ----------
b2 = make_bridge()
b2.engine_capabilities[87] = {'name': 'MD SW1200 #1938', 'protowhistle': False}
b2.engine_names['87'] = 'MD SW1200 #1938'
check('cached engine skips query', b2._needs_capability_query(87) is False)
check('unknown engine needs query', b2._needs_capability_query(86) is True)
check('force overrides cache', b2._needs_capability_query(87, force=True) is True)

# ---------- backoff: repeated failures defer retries ----------
b3 = make_bridge()
for _ in range(3):
    b3._record_capability_query_result(86, False)
check('after 3 fails, deferred', b3._needs_capability_query(86) is False)
# simulate backoff timestamp far in the past -> ready again
fails, _ = b3._cap_query_backoff[86]
b3._cap_query_backoff[86] = (fails, time.time() - 400)
check('after backoff elapses, ready', b3._needs_capability_query(86) is True)
b3._record_capability_query_result(86, True)
check('success clears backoff', 86 not in b3._cap_query_backoff)
# first two failures still allow immediate retry
b3._record_capability_query_result(86, False)
b3._record_capability_query_result(86, False)
check('under 3 fails, still ready', b3._needs_capability_query(86) is True)

# ---------- persistence roundtrip: int keys survive JSON ----------
b4 = make_bridge()
b4.engine_capabilities[87] = {'name': 'X', 'type': 5, 'protowhistle': True}
b4.discovered_mth_engines = {'86': 87}
b4.available_mth_engines = [87]
b4.engine_names = {'87': 'X'}
with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, 'engine_mappings.json')
    b4.ENGINE_MAPPINGS_FILE = path
    b4._save_engine_mappings()
    b5 = make_bridge()
    b5.ENGINE_MAPPINGS_FILE = path
    b5._load_engine_mappings()
    check('caps reload with int keys', b5.engine_capabilities.get(87, {}).get('protowhistle') is True)
    check('names reload', b5.engine_names.get('87') == 'X')
    # second save with same content must be skipped (no file rewrite)
    mtime1 = os.path.getmtime(path)
    time.sleep(0.02)
    b4._save_engine_mappings()
    check('unchanged save skipped', os.path.getmtime(path) == mtime1)

print()
n = len(PASS); ok = sum(1 for _, c in PASS if c)
print(f'{ok}/{n} passed')
sys.exit(0 if ok == n else 1)
