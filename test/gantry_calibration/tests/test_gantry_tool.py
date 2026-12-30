import io, sys, contextlib, tempfile
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'tools'))
import gantry_cal as g

class FakeLink:
    last = None
    def __init__(self, *a, **k):
        self.cmds = []; self.state = 0; self.fault = 0; self.fault_detail = 0
        self.status = 0; self.move_result = 2; self.move_reject = 0; self.dump_called = None
        self.ext_version = g.GC_EXT_VERSION; self.ext_caps = 3; self.move_timeout_ms = 0
        self.read_seq = []; self.post_move_seq = []; self.move_after_cmd = 4
        FakeLink.last = self
    def __enter__(self): return self
    def __exit__(self, *a): pass
    def read(self):
        if self.read_seq:
            self.state = self.read_seq.pop(0)
        mb = {k: 0 for k in g.FIELDS}; mb['magic'] = g.MAGIC; mb['state'] = self.state
        mb['fault'] = self.fault; mb['fault_detail'] = self.fault_detail; mb['status'] = self.status
        return mb
    def read_ext(self):
        e = {k: 0 for k in g.EXT_FIELDS}
        e['magic'] = g.GC_EXT_MAGIC; e['version'] = self.ext_version; e['length'] = len(g.EXT_FIELDS)*4
        e['caps'] = self.ext_caps; e['move_timeout_ms'] = self.move_timeout_ms
        e['move_result'] = self.move_result; e['move_reject'] = self.move_reject
        return e
    def send_cmd(self, name, a0=0, a1=0, a2=0, timeout=1.0):
        self.cmds.append((name, a0, a1, a2))
        if name == 'arm': self.state = 4
        elif name == 'move_to':
            if self.status != 0:
                pass
            else:
                self.state = self.move_after_cmd
                if self.post_move_seq: self.read_seq = list(self.post_move_seq)
        elif name in ('move_stop', 'hold'):
            self.read_seq = []
            self.state = 4
        return self.read()
    def bump_hb(self): pass
    def dump_log(self, path):
        self.dump_called = str(path)
        Path(path).write_text('', encoding='utf-8')
        return {'capacity': 1024, 'tick_us': 4000}, 0

def run(argv, state=0, status=0, move_result=2, **kw):
    fake = FakeLink()
    fake.state = state; fake.status = status; fake.move_result = move_result
    for k, v in kw.items(): setattr(fake, k, v)
    old = g.Link; g.Link = lambda *a, **k: fake
    out = io.StringIO()
    old_argv = sys.argv
    try:
        sys.argv = ['gantry_cal.py', '--dap', 'testdap'] + argv
        with contextlib.redirect_stdout(out):
            g.main()
    finally:
        g.Link = old; sys.argv = old_argv
    return fake, out.getvalue()

def main():
    f, out = run(['--move-height', '4000'])
    assert ('arm', 0, 0, 0) in f.cmds, f.cmds
    assert ('move_to', 0, 4000, 4000) in f.cmds, f.cmds
    assert '到达目标 DONE' in out, out
    f, out = run(['--move-lift', '1000', '6000'], state=4)
    assert ('move_to', 0, 1000, 6000) in f.cmds, f.cmds
    f, out = run(['--move-extend', '12000'], state=4)
    assert ('move_to', 1, 12000, 0) in f.cmds, f.cmds
    f, out = run(['--move-stop'], state=4)
    assert ('move_stop', 0, 0, 0) in f.cmds, f.cmds
    f, out = run(['--gain', 'left', 'pos_kp', '2.0', '--gain', 'left', 'ff_up', '6000', '--gain', 'ext', 'hold_kv', '0.12'])
    assert ('set_gain', 0, 0, 2000) in f.cmds, f.cmds
    assert ('set_gain', 0, 8, 6000) in f.cmds, f.cmds
    assert ('set_gain', 2, 7, 120) in f.cmds, f.cmds
    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / 'log.jsonl'
        f, out = run(['--dump-log', str(p)])
        assert f.dump_called == str(p), f.dump_called
        assert 'LOG_DUMP_OK' in out, out
    f, out = run(['--move-height', '4000'], state=4, move_result=4)
    assert 'TIMEOUT' in out and '到达目标 DONE' not in out, out
    f, out = run(['--move-height', '4000'], state=4, status=1, move_result=5)
    assert 'REJECTED' in out, out
    # 错误版本/缺少能力拒绝定点
    try:
        run(['--move-height', '4000'], state=4, ext_version=1)
        raise AssertionError('wrong version accepted')
    except RuntimeError as e:
        assert '版本' in str(e) or '扩展邮箱' in str(e)
    try:
        run(['--move-height', '4000'], state=4, ext_caps=0)
        raise AssertionError('caps accepted')
    except RuntimeError:
        pass
    # 持续 MOVE -> STOPPING -> HOLD 并读出 DONE
    f, out = run(['--move-height', '4000'], state=4, move_after_cmd=6, post_move_seq=[6, 6, 3, 4])
    assert '到达目标 DONE' in out, out
    # 主机等待超时：发送受控 stop 并确认最终状态
    f, out = run(['--move-height', '4000'], state=4, move_after_cmd=6, post_move_seq=[6]*100, move_result=4)
    assert ('HOST_TIMEOUT' in out) and ('move_stop' in [c[0] for c in f.cmds]) and ('HOST_STOP_CONFIRMED' in out), out
    assert '到达目标 DONE' not in out, out
    print('ok gantry tool mock tests')

if __name__ == '__main__':
    main()
