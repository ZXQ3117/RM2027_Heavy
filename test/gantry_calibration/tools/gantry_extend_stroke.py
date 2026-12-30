#!/usr/bin/env python3
"""MC02 gantry_position：ID3前伸/回退全程脚本（带心跳、采样日志）。

默认流程：先收回到低端安全位 -> 伸出到高端安全位 -> 全行程收回到低端安全位；可 --cycles N 重复。
目标按当前标定端点自动保留 GC_LIMIT_BAND 附近余量：low=ext_low+200, high=ext_high-200；
也可 --low/--high 显式指定（counts，相对当前标定零点）。
每 0.25s 采样一次写入 JSONL；移动期间持续发送板端心跳，失联超过250ms板端会受控停止。
"""
import argparse, json, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
import gantry_cal as g

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--elf', type=Path, default=ROOT / '.pio/build/gantry_position/firmware.elf')
    ap.add_argument('--dap', default='305410062834')
    ap.add_argument('--low', type=int, help='回退/收回目标 counts（默认 ext_low+200）')
    ap.add_argument('--high', type=int, help='前伸目标 counts（默认 ext_high-200）')
    ap.add_argument('--cycles', type=int, default=1)
    ap.add_argument('--timeout', type=float, default=45.0, help='单段移动等待超时 s')
    ap.add_argument('--log', type=Path, help='采样 JSONL 路径（默认 runs/20261229-MC02龙门架定点实车验证/extend_stroke_samples.jsonl）')
    ap.add_argument('--disarm', action='store_true', help='结束后失能（默认保持HOLD）')
    a = ap.parse_args()
    log_path = a.log or (ROOT.parent.parent / 'coordination/runs/20261229-MC02龙门架定点实车验证' / 'extend_stroke_samples.jsonl')
    log_path.parent.mkdir(parents=True, exist_ok=True)
    samples = []
    t_start = time.time()

    def record(link, name, mb, ext, print_it=False):
        r = {'t': round(time.time() - t_start, 3), 'name': name,
             'state': g.STATES[mb['state']] if mb['state'] < len(g.STATES) else mb['state'],
             'fault': g.FAULTS[mb['fault']] if mb['fault'] < len(g.FAULTS) else mb['fault'],
             'fault_detail': mb['fault_detail'],
             'pos': [mb['pos0'], mb['pos1'], mb['pos2']],
             'cur': [mb['current0'], mb['current1'], mb['current2']],
             'temp': [mb['temp0'], mb['temp1'], mb['temp2']],
             'hold_input_lost': mb['res0'] & 1}
        if ext:
            r.update({'move_result': g.MOVE_RESULTS[ext['move_result']] if ext['move_result'] < len(g.MOVE_RESULTS) else ext['move_result'],
                      'move_reject': g.MOVE_REJECTS[ext['move_reject']] if ext['move_reject'] < len(g.MOVE_REJECTS) else ext['move_reject'],
                      'move_target': [ext['move_target0'], ext['move_target1'], ext['move_target2']],
                      'move_elapsed_ms': ext['move_elapsed_ms'], 'move_done_mask': ext['move_done_mask'],
                      'lift_diff': [ext['lift_diff_base'], ext['lift_diff_now']],
                      'axis_ilim': [ext['axis_ilim0'], ext['axis_ilim1'], ext['axis_ilim2']],
                      'need_fresh': ext['need_fresh_cmd']})
        samples.append(r)
        with open(log_path, 'a', encoding='utf-8') as f:
            f.write(json.dumps(r, ensure_ascii=False) + '\n')
        if print_it:
            print(json.dumps(r, ensure_ascii=False))
        return r

    with g.Link(a.elf, a.dap) as link:
        mb = link.read(); ext = link.read_ext()
        if not mb['zero_valid'] or mb['endpoint_mask'] != 0xF or not ext:
            raise SystemExit(f"标定/扩展邮箱无效: zero_valid={mb['zero_valid']} endpoint_mask=0x{mb['endpoint_mask']:x} ext={bool(ext)}")
        if mb['state'] == 5:
            raise SystemExit(f"FAULT {g.FAULTS[mb['fault']]}，请先排障/复位")
        low = a.low if a.low is not None else mb['ext_low'] + 200
        high = a.high if a.high is not None else mb['ext_high'] - 200
        print(f"ID3行程: ext_low={mb['ext_low']} ext_high={mb['ext_high']} 使用 low={low} high={high} cycles={a.cycles}")
        print(f"参数: ext={ {k:ext[k] for k in ('rpm_param','current_param','sync_limit')} } log={log_path}")
        if mb['state'] == 0:
            mb = link.send_cmd('arm'); print('ARM ->', g.STATES[mb['state']])
        if mb['state'] != 4:
            raise SystemExit(f"当前状态 {g.STATES[mb['state']] if mb['state']<len(g.STATES) else mb['state']}，需HOLD")
        link.send_neutral_hb(0.04)
        record(link, 'init', mb, ext, True)

        def move_to(target, name):
            print(f"=== {name} target={target} ===")
            link.send_neutral_hb(0.03)
            mb = link.send_cmd('move_to', 1, int(target), 0)
            ext = link.read_ext()
            print('cmd status', mb['status'], 'move_result', ext['move_result'] if ext else None)
            if mb['status'] != 0:
                record(link, name + '_rejected', mb, ext, True)
                raise RuntimeError(f'move_to rejected: status={mb["status"]} reject={ext["move_reject"] if ext else "?"}')
            t0 = time.time(); last_log = 0.0; last_print = t0
            while True:
                link.bump_hb(); time.sleep(0.02)
                nowt = time.time()
                if nowt - last_log >= 0.25:
                    last_log = nowt
                    mb = link.read(); ext = link.read_ext()
                    record(link, name, mb, ext, False)
                    if nowt - last_print >= 1.0:
                        last_print = nowt
                        print(f"t={nowt-t0:.2f}s state={g.STATES[mb['state']] if mb['state']<len(g.STATES) else mb['state']} "
                              f"pos={[mb['pos0'],mb['pos1'],mb['pos2']]} cur={[mb['current0'],mb['current1'],mb['current2']]} "
                              f"result={g.MOVE_RESULTS[ext['move_result']] if ext else None} fault={mb['fault']}")
                if mb['state'] != 6 or (ext and ext['move_result'] in (2, 3, 4, 5)):
                    break
                if nowt - t0 > a.timeout:
                    print('TIMEOUT waiting move, sending move_stop')
                    link.send_cmd('move_stop')
                    time.sleep(0.5)
                    mb = link.read(); ext = link.read_ext()
                    record(link, name + '_timeout', mb, ext, True)
                    break
            mb = link.read(); ext = link.read_ext()
            record(link, name + '_end', mb, ext, True)
            if mb['state'] == 5:
                raise RuntimeError(f"FAULT {g.FAULTS[mb['fault']]} during {name}")
            return mb

        def move_reach(target, name, max_tries=3):
            """单段移动；若固件20s单次定点超时但已接近目标，则新发定点命令补完剩余行程。"""
            mb = move_to(target, name)
            for k in range(1, max_tries):
                ext = link.read_ext()
                res = ext['move_result'] if ext else 0
                err = abs(mb['pos2'] - target)
                if res == 2 or err <= 200:
                    return mb
                print(f"{name} 未到位(result={g.MOVE_RESULTS[res] if res<len(g.MOVE_RESULTS) else res} pos={mb['pos2']} target={target} err={err})，重发定点补走 {k}/{max_tries-1}")
                mb = move_to(target, f"{name}_retry{k}")
            return mb

        move_reach(low, 'retract_to_low')
        for c in range(max(1, a.cycles)):
            move_reach(high, f'extend_high_r{c+1}')
            move_reach(low, f'retract_low_r{c+1}')
        mb = link.read(); ext = link.read_ext()
        record(link, 'final', mb, ext, True)
        if a.disarm:
            mb = link.send_cmd('disarm'); record(link, 'disarmed', mb, link.read_ext(), True)

if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        sys.exit(f"ERROR: {exc}")
