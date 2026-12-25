import csv
import hashlib
import json
import math
import shutil
import sys
from pathlib import Path

ROOT = Path.cwd()
sys.path.insert(0, str(ROOT / 'TrackLab'))
from mygo_archive import catalog_entries, encoded

BATCH = '20261203-162148-37ec521-photo-8fa28e'
source = ROOT / 'TrackLab/output/mygo-runs' / BATCH
archive = ROOT / 'MyGo/simulate/runs/archive-20261203'
archive_runs = archive / 'host/track-lab/output/mygo-runs'
destination = archive_runs / BATCH
old_manifest = (archive / 'SHA256SUMS').read_bytes()
old_readme = (archive / 'README.md').read_bytes()
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()

def analyze(batch):
    results = json.loads((batch / 'results.json').read_bytes())
    rows = []
    for result, directory in zip(results, sorted(batch.glob('run-*')), strict=True):
        telemetry = json.loads((directory / 'telemetry.json').read_bytes())
        audit = json.loads((directory / 'audit.json').read_bytes())
        with (directory / 'photo-events.csv').open(newline='', encoding='utf-8') as stream:
            events = list(csv.DictReader(stream))
        frames = telemetry['frames']
        straight = [f for f in frames if f['phase'] == 1]
        bad = sum(f['valid'] == 0 for f in straight)
        fault_frame = next((f for f in frames if f['fault']), None)
        final = frames[-1]
        last_event = events[-1]
        step = last_event['step']
        candidate = next((e for e in events if e['step'] == step and e['reason'] == '1'), last_event)
        transitions = [e for i, e in enumerate(events) if e['step'] == step and
                       (i == 0 or any(e[k] != events[i-1][k] for k in ('step', 'phase', 'reason')))]
        sample = min(frames, key=lambda f: abs(f['t'] - int(candidate['ms']) / 1000))
        assert result['gates'] == len(audit['gates'])
        assert result['turns'] == sum(t['passed'] for t in audit['turns'])
        assert result['passed'] == audit['passed']
        assert result['controller_corners'] == final['corners']
        assert result['fault'] == final['fault']
        assert result['drive_s'] == round(telemetry['summary']['time_s'] - telemetry['summary']['first_wheel_ms']/1000, 3)
        row = dict(result, straight_invalid_frames=bad, straight_frames=len(straight),
                   straight_invalid_ratio=bad / len(straight),
                   **{k: audit[k] for k in ('straight_p95_error_m', 'straight_max_error_m',
                       'peak_bend_offset_m', 'turn_mean_wheel_rps_median', 'parked_at_start')},
                   peak_ground_speed_mps=max(abs(f['ground_speed_mps']) for f in frames),
                   fault_sample={k: fault_frame[k] for k in ('t','x','y','h','valid')} if fault_frame else None,
                   final_sample={k: final[k] for k in ('t','x','y','h','l','r','pl','pr','fan')},
                   distance_to_start_m=math.dist((final['x'],final['y']), telemetry['numbered_course']['vertices'][0]),
                   candidate_sample={k: sample[k] for k in ('t','x','y')},
                   candidate_event=candidate, terminal_event=last_event, terminal_step_transitions=transitions,
                   summary=telemetry['summary'], trial=telemetry['trial'])
        rows.append(row)
    return rows

current = analyze(source)
previous = analyze(archive_runs / '20261203-153951-291f770-photo-ade617')
reference = analyze(archive_runs / '20261203-153932-9ad4274-photo-13d85e')
assert not destination.exists(), destination
shutil.copytree(source, destination)
shutil.copyfile(ROOT / 'TrackLab/output/latest-working-test-20261203.log', destination / 'run.log')
shutil.copyfile(Path(__file__), destination / 'analysis-script.py')
(destination / 'previous-SHA256SUMS.txt').write_bytes(old_manifest)
(destination / 'analysis.json').write_text(json.dumps(dict(current=current, previous=previous, reference=reference), ensure_ascii=False, indent=2), encoding='utf-8')

def table(headers, rows):
    return '\n'.join(['| ' + ' | '.join(headers) + ' |', '| ' + ' | '.join(['---'] * len(headers)) + ' |'] +
                     ['| ' + ' | '.join(map(str,row)) + ' |' for row in rows])

def coord(f):
    return f"({f['x']:.6f}, {f['y']:.6f})"

lines = ['# 最新修复工作区 TrackLab 五趟闭环实测', '',
         f'批次 `{BATCH}`；源码 ID `{current[0]["trial"]["source_id"]}`（working-tree，非 Git 提交号）。', '',
         '` .\\TrackLab\\.venv\\python.exe TrackLab/run.py --firmware mygo --working-tree --seeds 1 2 3 4 5 `', '',
         '运行目录 `E:\\InteligentAutomove`，退出码 0，墙钟耗时 20.016 s。Python 3.12.16 / NumPy 2.3.5 / Pillow 13.0.0 / GCC 8.1.0；dimensions-v2 地图，40 rps 档、35% 负压、连续相机场周期 20 ms、年龄 15 ms，物理模型 field-40rps-powered-fan-20261201。完整版本、模型及执行文件哈希见各趟 telemetry.json 的 trial。', '',
         '## 逐种子统计', '',
         table(['种子','gates','turns','controller_corners','passed','fault','drive_s','直行 valid=0 / 总帧','占比'],
               [[r['seed'],r['gates'],r['turns'],r['controller_corners'],str(r['passed']).lower(),r['fault'],f"{r['drive_s']:.3f}",f"{r['straight_invalid_frames']}/{r['straight_frames']}",f"{100*r['straight_invalid_ratio']:.3f}%"] for r in current]), '',
         table(['种子','straight_p95_error_m','straight_max_error_m','peak_bend_offset_m','turn_mean_wheel_rps_median','地速峰值 m/s'],
               [[r['seed']]+[f"{r[k]:.6f}" for k in ('straight_p95_error_m','straight_max_error_m','peak_bend_offset_m','turn_mean_wheel_rps_median','peak_ground_speed_mps')] for r in current]), '',
         '口径：失线帧占比按 telemetry.frames 中全部 phase==1 样本计算，含轮驱启动前的直行准备帧，不是独立相机曝光帧或时间加权比例。横偏与弯中轮速直接采用 audit：直道误差按内部 corners 对应线段、剔除线段首尾各 0.12 m 后统计，未额外以 phase==1 过滤；轮速为 phase==3 时 (l+r)/2 的中位数。peak_bend_offset_m 是 phase==3 距相邻进出线段的最小距离之最大值，沿用“出弯偏移”名称，不代表仅出弯恢复阶段。地速取所有帧 ground_speed_mps 绝对值峰值。drive_s 为首次轮驱至切驱，不含额外 0.75 s 停驱滑行记录。', '',
         '## 未完赛定位', '',
         '五趟 audit 均确认前 16 个物理弯和前 16 个路标正确，内部计数同为 16。下一个目标是第 17 弯（右转），弯心 `(3.806801, 0.780000)`，从向东转为向南；路标 17 位于 `(3.806801, 0.919468)`，尚未通过。CSV step=17 从 0 计数，表示路线表第 18 步；路线表含一次显式直穿，因此不是“第 18 个弯”。', '',
         table(['种子','首次该步候选 ms','候选车位 m','切驱时刻 s','故障切驱坐标 m','滑行结束坐标 m','距起终点 m'],
               [[r['seed'],r['candidate_event']['ms'],coord(r['candidate_sample']),f"{r['fault_sample']['t']:.3f}",coord(r['fault_sample']),coord(r['final_sample']),f"{r['distance_to_start_m']:.6f}"] for r in current]), '',
         '候选车位采用最接近事件时刻的遥测样本；切驱使用第一条 fault!=0 样本（均与终止事件时刻一致），滑行结束使用最后一帧。坐标系 y 向南为正。五趟均未进入第 17 弯的 phase==3，仍在弯心前即切驱。', '',
         table(['种子','候选 reason=1 ms','首次 reason=3 ms','最终 fault=6 ms','最终 corner_frames / strong','末次 line_ms','CSV 末端 range_mm'],
               [[r['seed'],r['candidate_event']['ms'],next(e['ms'] for e in r['terminal_step_transitions'] if e['reason']=='3'),r['terminal_event']['ms'],f"{r['terminal_event']['corner_frames']} / {r['terminal_event']['strong']}",r['terminal_event']['line_ms'],r['terminal_event']['range_mm']] for r in current]), '',
         '直接原因：photo-events.csv 最终 photo_phase=6、reason=3，route_plan.h 将 3 定义为 PHOTO_REASON_BRAKING_WINDOW；vehicle_app.c 将此规划故障映射为 DISTANCE（故障码 6，里程保护）。该保护表示控制器未能在有效入弯窗口内授权起转。候选已达双帧强确认，随后命令 mean_mm_s=0，最终安全切驱；不是上一轮的故障 4 失线停机。最后 line_ms 距切驱仅 21 ms，不能用末帧 valid=0 推断本轮由 441 ms 失线保护导致。', '',
         '证据边界：当前 TrackLab/mygo_board.c 的模块化分支记录 range_mm 时使用 vehicle_model_route_odo(左右计数)，而 vehicle_app.c 的 vehicle_odo 还加了 powered_odo_correction。CSV range_mm 与规划器内部 range_min/range_max 因而存在口径差异，负数不能直接证明车辆已越过物理弯心，也不能据此断言误识别了元器件。当前日志未单列内部修正里程、证据 fresh/obscured、候选时间年龄，无法唯一判定具体是哪个入弯窗口子条件触发。可确定的问题集中在第 17 弯的候选位置/里程补偿、证据有效期与入弯制动窗口交接；本任务未修改任何固件或仿真器以补录这些量。', '',
         '## 终点与停车核对', '',
         '目标起终点 `(1.633382, 0.000000)`。五趟 passed=false、parked_at_start=false，均未返回终点，不能将故障停稳算作完赛停车精度。上表仅报告到终点的剩余欧氏距离；末帧双轮已近零且 pl/pr/fan 均为 0，说明保护切驱后已停稳。', '',
         '## 与上一轮及参考版逐种子对比', '',
         table(['种子','291f770 弯/内部计数/故障','本次 弯/内部计数/故障','9ad4274 弯/内部计数/故障','本次较上一轮弯数差','本次较参考版弯数差'],
               [[r['seed'],f"{p['turns']}/{p['controller_corners']}/{p['fault']}",f"{r['turns']}/{r['controller_corners']}/{r['fault']}",f"{b['turns']}/{b['controller_corners']}/{b['fault']}",r['turns']-p['turns'],r['turns']-b['turns']] for r,p,b in zip(current,previous,reference)]), '',
         table(['版本','逐种子直行无效帧占比 %','直道 P95 范围 m','直道最大偏移范围 m','弯中偏移峰值范围 m','弯中轮速中位数范围 rps','地速峰值范围 m/s','完赛'],
               [[label,', '.join(f"{100*r['straight_invalid_ratio']:.3f}" for r in rows)]+[f"{min(r[k] for r in rows):.6f}–{max(r[k] for r in rows):.6f}" for k in ('straight_p95_error_m','straight_max_error_m','peak_bend_offset_m','turn_mean_wheel_rps_median','peak_ground_speed_mps')]+[f"{sum(r['passed'] for r in rows)}/5"] for label,rows in [('291f770',previous),('37ec521',current),('9ad4274',reference)]]), '',
         '上一轮 291f770 五趟均在第 10 弯未起转后故障 4；本次该位置已全部正确通过，正确弯数从 9 提升至 16，直行无效帧占比和横偏均降低。参考版正确弯数为 8、20、20、20、20，本次种子 1 多 8 弯，种子 2–5 各少 4 弯，五趟平均正确弯数 16，参考版为 17.6，仍不能声称整体优于参考版。参考版种子 1/2/4/5 的内部计数超前于物理审计，部分大横偏包含跑偏末段；各版行程与阶段样本不同，指标范围不是等长共同路段的控制性能比较。以上仅为同地图、同种子主机仿真，不构成实车验证。', '',
         '[批次回放](index.html) · [原始结果](results.json) · [运行输出](run.log) · [完整分析数据](analysis.json) · [归档前哈希清单](previous-SHA256SUMS.txt)', '']
(destination / 'result.md').write_text('\n'.join(lines), encoding='utf-8')
manifests = sorted(archive_runs.glob('*/entries.json'), reverse=True)
catalog = catalog_entries(manifests)
(archive_runs / 'catalog.js').write_text('window.MYGO_CATALOG=' + encoded(catalog).replace('<', r'\u003c') + ';', encoding='utf-8')
section = f'''\n## 最新修复后工作区实测：37ec521\n\n批次 `{BATCH}`，Python 3.12.16，以 `--firmware mygo --working-tree --seeds 1 2 3 4 5` 执行，退出码 0。五趟 gates/turns/controller_corners 均为 16/16/16，passed 均为 false、fault 均为 6；轮驱时长依次 16.134、15.994、16.214、16.054、16.114 s。\n\n直行 `phase==1` 无效帧占比分别 1.365%、1.636%、1.868%、1.690%、1.661%；直道 P95 横偏 0.045219–0.048564 m，最大横偏 0.054235–0.058088 m，弯中偏移峰值 0.0788–0.0847 m，弯中双轮均速中位数 8.937–9.205 rps，地速峰值 1.129–1.139 m/s。\n\n五趟均在第 17 个物理弯（弯心 `(3.806801, 0.780000)`，右转）前触发 `PHOTO_REASON_BRAKING_WINDOW`，映射为故障 6 里程保护，未进入该弯转向。相比上一轮 `291f770` 均多正确通过 7 弯，已通过原第 10 弯故障点；对照参考版 `9ad4274`，种子 1 多 8 弯，其余各少 4 弯，三组完赛仍均为 0/5。CSV 的 range_mm 未纳入固件 powered_odo_correction，不能直接视为内部入弯剩余距离；详见报告。\n\n[逐种子指标、故障时序与停驱坐标](host/track-lab/output/mygo-runs/{BATCH}/result.md) · [结果 JSON](host/track-lab/output/mygo-runs/{BATCH}/results.json) · [五趟回放](host/track-lab/output/mygo-runs/{BATCH}/index.html) · [运行输出](host/track-lab/output/mygo-runs/{BATCH}/run.log)\n\n完整复制本批次原始文件并逐文件校验相同，catalog 使用 `TrackLab/mygo_archive.py::catalog_entries` 汇总全部批次。SHA256SUMS 保留全部旧路径条目，新增本批文件；README.md 和 catalog.js 按更新后内容重算哈希，原哈希另存于本批 previous-SHA256SUMS.txt。\n'''
(archive / 'README.md').write_bytes(old_readme + section.encode('utf-8'))
assert (archive / 'README.md').read_bytes()[:len(old_readme)] == old_readme
originals = [p for p in source.rglob('*') if p.is_file()]
assert all(sha(p) == sha(destination / p.relative_to(source)) for p in originals)
assert len(catalog) == sum(len(json.loads(p.read_bytes())) for p in manifests)
protected = json.loads((ROOT / 'TrackLab/output/pretest-protected-20261203.json').read_text())
actual = {p.relative_to(ROOT).as_posix():sha(p) for p in (ROOT/'MyGo/tc264-seekfree').rglob('*') if p.is_file()}
assert actual == protected, 'Protected firmware changed during test'
old_entries = dict((line.split(None,1)[1].strip(),line.split(None,1)[0]) for line in old_manifest.decode().splitlines())
files = sorted(p for p in archive.rglob('*') if p.is_file() and p.name != 'SHA256SUMS')
new_entries = {p.relative_to(archive).as_posix():sha(p) for p in files}
assert old_entries.keys() <= new_entries.keys()
changed = [n for n,h in old_entries.items() if new_entries[n] != h]
assert set(changed) == {'README.md','host/track-lab/output/mygo-runs/catalog.js'}, changed
(archive / 'SHA256SUMS').write_text(''.join(f'{h}  {n}\n' for n,h in new_entries.items()), encoding='utf-8', newline='\n')
assert all(sha(archive/n) == h for n,h in new_entries.items())
print(json.dumps(dict(batch=BATCH, copied_original_files=len(originals), catalog_batches=len(manifests), catalog_entries=len(catalog), verified_hashes=len(new_entries), retained_old_entries=len(old_entries), updated_old_paths=changed, protected_files_unchanged=len(protected)),indent=2))
