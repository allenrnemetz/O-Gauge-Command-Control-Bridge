"""Regression tests for the v1.7.15 audit fixes (P1-P10)."""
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
    b.engine_mappings = {}
    b.discovered_mth_engines = {'85': 86, '86': 87}
    b.current_lionel_engine = 85
    b._lashup_creation_in_progress = False
    b._lashup_direction_states = {}
    b._lashup_current_speed = {}
    b._lashup_tmcc_speed = {}
    b._last_consist_activity = 0
    b.queried_trains = set()
    b.pending_train_queries = set()
    b.pdi_client = B.PdiClient(b)
    b.button_states = {}
    b.last_whistle_time = 0.0
    b.whistle_timeout = 0.5
    b.last_command_time = {}
    b.engine_directions = {}
    b.bell_states = {}
    b.bell_button_press_time = {}
    b.wled_controller = None
    b.legacy_parser = B.LegacyProtocolParser(b)
    b.legacy_enabled = True
    return b

# ---------- P3: SER2 unstuff must keep escaped byte verbatim ----------
stuffed = bytes([0x10, 0xDE, 0xD1, 0x20, 0xDE, 0xDE, 0xDE, 0xDF, 0x30])
check('P3 unstuff verbatim', B.PdiClient._unstuff_bytes(stuffed) ==
      bytes([0x10, 0xD1, 0x20, 0xDE, 0xDF, 0x30]))

# ---------- P2: clear path sends m4/F0 to flag-tagged member ----------
b = make_bridge()
class FakeLM:
    def get_mth_id_for_tr(self, tr): return 102
    def clear_lashup(self, tr): return [0x56, 0xD7]   # DCS86 fwd, DCS87 reversed
b.lashup_manager = FakeLM()
sent = []
b.send_wtiu_command = lambda cmd, engine=None: sent.append((cmd, engine)) or True
b.handle_lashup_command({'type': 'consist', 'value': 'clear', 'train_id': 88})
check('P2 m4/F0 reach reversed member',
      sent == [('m4', 85), ('F0', 85), ('m4', 86), ('F0', 86)])

# ---------- P1: U success path doesn't crash + head select ----------
class FakeSocket:
    def __init__(self, responses, block_once=False):
        self.responses = list(responses)
        self.sent = []
        self.block_once = block_once
    def setblocking(self, _): pass
    def settimeout(self, _): pass
    def send(self, data): self.sent.append(bytes(data))
    def recv(self, _n):
        # First call can simulate "no stale data" for the nonblocking flush
        if self.block_once:
            self.block_once = False
            raise BlockingIOError()
        if self.responses: return self.responses.pop(0)
        raise TimeoutError()

b = make_bridge()
b.mth_socket = FakeSocket([b'U...okay', b'y86okay'], block_once=True)
ok = B.LionelMTHBridge.create_mth_lashup(b, 102, ',56D7' + chr(0xFF), max_retries=1)
order = b.mth_socket.sent
check('P1 U success returns True', ok is True)
check('P1 y102 before U', order[0].startswith(b'y102') and order[1].startswith(b'U56D7'))
check('P1 head select y86 after U', order[2] == b'y86\r\n')

# ---------- P4: fragmented PDI broadcast reassembly ----------
b = make_bridge()
calls = []
b.lashup_manager = type('LM', (), {'update_lashup': lambda s, tr, c: calls.append((tr, c))})()
record = bytearray(120)
record[50] = 0xD1   # exercises stuffing inside record data
record[60] = 0xDE
record[67] = 0x01   # consist flags byte offset in consist_block (HEAD FWD)
record[68] = 85     # engine id
stuffed, cksum = B.PdiClient._calculate_checksum_and_stuff(bytes([0x21, 88, 0x02]) + bytes(record))
wire = bytes([B.PDI_SOP]) + stuffed + cksum + bytes([B.PDI_EOP])
cut = len(wire) // 2
b._process_pdi_broadcast(wire[:cut])
check('P4 first fragment does not fire', len(calls) == 0)
b._process_pdi_broadcast(wire[cut:])
check('P4 reassembled packet parsed', len(calls) == 1 and calls[0][0] == 88
      and any(c.tmcc_id == 85 for c in calls[0][1]))

# ---------- P5: WiFi recv_pdi binary framing + checksum ----------
b2 = make_bridge()
client = B.Base3WiFiClient(b2)
payload = bytes([0x26, 0x01, 0x02, 0x00, 0xD1, 0xDF])  # contains D1/DF data bytes
stuffed, cksum = B.Base3WiFiClient._calc_checksum_and_stuff(payload)
wire = bytes([B.PDI_SOP]) + stuffed + cksum + bytes([B.PDI_EOP])
hexstr = wire.hex().upper().encode()
client.socket = FakeSocket([hexstr[:len(hexstr)//2 + 1], hexstr[len(hexstr)//2 + 1:]])
client.connected = True
got = client.recv_pdi(timeout=1.0)
check('P5 packet with stuffed D1/DF data parses', got == wire and got[1] == 0x26)

# bad checksum must be rejected
bad = bytearray(wire); bad[3] ^= 0x55
client.socket = FakeSocket([bad.hex().upper().encode()])
got = client.recv_pdi(timeout=1.0)
check('P5 corrupt packet rejected', got is None)

# ---------- P6: corrupt config falls back to defaults ----------
c = B.Config.__new__(B.Config)
c.defaults = {'a': 1}
with tempfile.NamedTemporaryFile('w', suffix='.json', delete=False) as f:
    f.write('{"broken": ')   # truncated JSON
    c.config_file = f.name
check('P6 corrupt config -> defaults', c.load() == {'a': 1})

# atomic dump produces valid file
B._atomic_json_dump(c.config_file, {'x': 2})
check('P6 atomic dump readable', json.load(open(c.config_file)) == {'x': 2})
os.unlink(c.config_file)

# ---------- P8: TMCC1 0x10 -> numeric_0 (Cab-1L RESET) ----------
b3 = make_bridge()
cmd = b3.parse_tmcc_packet(bytes([0xFE, 0x02, 0x90]))
check('P8 0x10 -> numeric_0', cmd == {'type': 'function', 'value': 'numeric_0'})
# and it maps to F0
b3._numeric_reset_debounce = {}
check('P8 numeric_0 -> F0',
      b3.convert_to_mth_protocol(cmd) == 'F0')

# ---------- P10: whistle-off targets the engine it started on ----------
b4 = make_bridge()
b4.current_lionel_engine = 85
b4.parse_tmcc_packet(bytes([0xFE, 0x2A, 0x9C]))   # horn press on eng85
b4.current_lionel_engine = 86                    # user switches engine
b4.last_whistle_time = time.time() - 60          # force timeout
sent2 = []
b4.send_wtiu_command = lambda cmd, engine=None: sent2.append((cmd, engine)) or True
b4.running = False
# run one monitor iteration manually
b4.running = True
t = threading.Thread(target=b4.monitor_whistle_timeout, daemon=True)
t.start(); time.sleep(0.3); b4.running = False; t.join(timeout=1)
check('P10 horn_off goes to starting engine', sent2 == [('bFFFD', 85)])

print()
fails = [n for n, c in PASS if not c]
print(f'{len(PASS) - len(fails)}/{len(PASS)} passed')
sys.exit(1 if fails else 0)
