#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""站点位置事实表只读一致性校验（单源方案 A）。

用途：把「站点位姿」的复制品放在同一把尺子下核对：
  固件 ST（firmware/esp32-chassis/src/chassis/Chassis_Stations.cpp）
    ↔ 桥镜像 params.STATION_POS_MM / STATION_ARRIVAL_HEADING_DEG
    ↔ docs 规范 §十二 站点表 / docs 跑图方案 §6.1 粗站点引用

判定：
  - 固件 ↔ 桥：任何不一致 = FAIL（exit 1）。桥镜像必须与编译进固件的表同值。
  - docs（docs/规范 §十二 站点表、docs/跑图方案 §6.1 层级口径）：不一致 = WARN（exit 0）；
    当前 docs 处于用户/Lead 要求的“有意冻结”状态，不能因旧文档阻塞。docs 行格式变化/
    解析不到 6 行同样只 WARN（不 crash）；文档解冻后加 --strict-docs 把这些差异升为 FAIL。
  - 固件源或桥 params.py 读取/解析失败（唯一必读口径缺失，无法判定）= exit 2。

只读：本脚本不写任何文件、不发请求、不碰设备。支持 --selftest（合成样本，不读仓库）与
--json（机器可读输出）。

用法：
  python script/check_station_facts.py                 # 人读输出（默认：docs 差异仅 WARN）
  python script/check_station_facts.py --json          # JSON（退出码同上）
  python script/check_station_facts.py --selftest      # 合成样本自证（不读仓库）
  python script/check_station_facts.py --strict-docs   # 文档解冻后：docs 差异也 FAIL
  python script/check_station_facts.py --repo-root DIR # 指定仓库根（默认脚本上一级）

退出码：
  0 = PASS：固件 ↔ 桥 6 站位置/航向全部一致（docs 差异按 WARN 列出，不影响退出码）
  1 = FAIL：固件 ↔ 桥存在任一不一致；或 --strict-docs 时 docs 存在不一致/不可解析
  2 = ENV ：固件 Chassis_Stations.cpp 或桥 params.py 无法读取/解析（关键口径缺失）
"""
import argparse
import ast
import json
import os
import re
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FW_STATIONS = os.path.join("firmware", "esp32-chassis", "src", "chassis", "Chassis_Stations.cpp")
BRIDGE_PARAMS = os.path.join("firmware", "maixcam-chassis", "app", "params.py")
DOC_SPEC = os.path.join("docs", "底盘固件架构与编码规范.md")
DOC_RUNMAP = os.path.join("docs", "跑图方案.md")

STATION_NAMES = {0: "启停区1", 1: "启停区2", 2: "二维码", 3: "原料区", 4: "粗加工", 5: "暂存区"}
NAME_TO_SID = {
    "启停区1": 0, "启停区2": 1, "二维码": 2, "二维码板前": 2,
    "原料区": 3, "原料": 3, "粗加工区": 4, "粗加工": 4, "暂存区": 5, "暂存": 5,
}
# 固件站表行：前 3 个字段（x, y, heading）必须能取到；has_ring/has_work/no_spin/work_x/work_y
# 等后续字段一律忽略（只校验位置/航向单源，字段增删不得让脚本解析失败）。
ROW_RE = re.compile(
    r"\{\s*(-?\d+(?:\.\d+)?)\s*f?\s*,\s*(-?\d+(?:\.\d+)?)\s*f?\s*,\s*(-?\d+(?:\.\d+)?)\s*f?\s*(?:,[^{}]*)?\}")
DOC_SPEC_ROW_RE = re.compile(
    r"\|\s*(\d)\s*\|\s*[^|]+\|\s*\(\s*(-?\d+)\s*,\s*(-?\d+)\s*\)\s*\|\s*(-?\d+)\s*\|")
DOC_RUNMAP_RE = re.compile(
    r"(启停区\s*1|启停区\s*2|二维码板前|二维码|原料区|原料|粗加工区|粗加工|暂存区|暂存)\s*"
    r"\(\s*(-?\d+)\s*,\s*(-?\d+)\s*\)\s*yaw\s*(-?\d+)")

# 解析错误（exit 2）用异常表达
class ParseError(Exception):
    pass


def _read(path):
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            return f.read()
    except OSError as exc:
        raise ParseError("无法读取 %s: %s" % (path, exc))


def _rel(path, base=None):
    ap = os.path.abspath(path)
    try:
        rp = os.path.relpath(ap, base or REPO)
    except ValueError:
        rp = ap
    return rp.replace("\\", "/")


def parse_firmware_st(text):
    """解析 Chassis_Stations.cpp 的 static ST 表 → {sid: {x,y,h}}。
    返回 (values, line)；values 必须恰好 6 行，否则 ParseError。"""
    m = re.search(
        r"static\s+const\s+route_station_t\s+ST\s*\[\s*ROUTE_ST_COUNT\s*\]\s*=\s*\{(.*?)\};",
        text, re.S)
    if not m:
        raise ParseError("找不到 ST 表（static const route_station_t ST[...] = {...};）")
    body = m.group(1)
    start_line = text.count("\n", 0, m.start(1)) + 1
    vals = {}
    for line in body.splitlines():
        rm = ROW_RE.search(line)
        if not rm:
            continue
        sid = len(vals)
        vals[sid] = {
            "x": float(rm.group(1)),
            "y": float(rm.group(2)),
            "h": float(rm.group(3)),
        }
    if len(vals) != 6:
        raise ParseError("ST 解析出 %d 行（期望 6 行）" % len(vals))
    return vals, start_line


def _literal_assign_dict(tree, name):
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1:
            tgt = node.targets[0]
            if isinstance(tgt, ast.Name) and tgt.id == name:
                try:
                    val = ast.literal_eval(node.value)
                except Exception as exc:
                    raise ParseError("%s 不是可静态求值的字面量: %s" % (name, exc))
                if not isinstance(val, dict):
                    raise ParseError("%s 不是 dict" % name)
                return val
    raise ParseError("params.py 中找不到 %s" % name)


def parse_bridge_params(text):
    """解析 params.py 的 STATION_POS_MM / STATION_ARRIVAL_HEADING_DEG（AST 字面量，无 import 副作用）。"""
    try:
        tree = ast.parse(text)
    except SyntaxError as exc:
        raise ParseError("params.py 语法错误: %s" % exc)
    pos_raw = _literal_assign_dict(tree, "STATION_POS_MM")
    hdg_raw = _literal_assign_dict(tree, "STATION_ARRIVAL_HEADING_DEG")
    pos, hdg = {}, {}
    for k, v in pos_raw.items():
        sid = int(k)
        try:
            x, y = v
        except Exception:
            raise ParseError("STATION_POS_MM[%r] 不是 (x,y) 二元组: %r" % (k, v))
        pos[sid] = {"x": float(x), "y": float(y)}
    for k, v in hdg_raw.items():
        hdg[int(k)] = float(v)
    if len(pos) != 6 or len(hdg) != 6:
        raise ParseError("桥镜像行数不是 6（pos=%d, heading=%d）" % (len(pos), len(hdg)))
    return pos, hdg


def parse_doc_spec_table(text):
    """解析 docs/规范 §十二 站点表 → {sid: {x,y,h}}（宽松：能解析几行返回几行）。
    行数是否齐全由调用方判 WARN —— doc 格式变化不得让脚本 crash。"""
    vals = {}
    for line in text.splitlines():
        m = DOC_SPEC_ROW_RE.search(line)
        if not m:
            continue
        sid = int(m.group(1))
        if sid in vals:
            continue
        vals[sid] = {"x": float(m.group(2)), "y": float(m.group(3)), "h": float(m.group(4))}
    return vals


def parse_doc_runmap_coarse(text):
    """解析 docs/跑图方案 §6.1「层级口径」引用段 → {sid: {x,y,h}}（宽松：返回解析到的最多行）。
    只取含 “层级口径” 的引用块，避免误读 §2.2 的机械臂级停靠点表。"""
    # 「层级口径」在文档里出现两次：第一次是 §2.2 的层级说明（不含六站值），第二次才是 §6.1
    # 的粗站点引用。逐个候选块解析，取解析到行数最多的块（齐全时即 6 站）；一段都没有就返回 {}，
    # 由调用方判 WARN —— doc 格式变化不得让脚本 crash。
    best = {}
    for m in re.finditer("层级口径", text):
        block = text[m.start(): m.start() + 900]
        vals = {}
        for mm in DOC_RUNMAP_RE.finditer(block):
            name = re.sub(r"\s+", "", mm.group(1))
            sid = NAME_TO_SID.get(name)
            if sid is None or sid in vals:
                continue
            vals[sid] = {"x": float(mm.group(2)), "y": float(mm.group(3)), "h": float(mm.group(4))}
        if len(vals) > len(best):
            best = vals
    return best


def _neq(a, b):
    return abs(float(a) - float(b)) > 1e-6


def compare(fw, bridge_pos, bridge_hdg, doc_spec, doc_runmap, doc_errors=None):
    """逐值比较，返回 (critical_list, docs_list, sources)。
    critical = 固件↔桥（必须 FAIL）；docs = 文档副本（默认 WARN，--strict-docs 时 FAIL）。
    doc_errors = {源: 原因}：该文档整体不可解析/格式变化（跳过逐值对比，按 WARN 处理）。"""
    critical, docs = [], []
    doc_errors = doc_errors or {}
    sources = {
        "firmware": {"stations": fw},
        "bridge": {"pos": bridge_pos, "heading": bridge_hdg},
        "docs_spec": doc_spec,
        "docs_runmap": doc_runmap,
    }
    for sid in range(6):
        name = STATION_NAMES.get(sid, "sid%d" % sid)
        f = fw.get(sid)
        if f is None:
            critical.append({"sid": sid, "station": name, "field": "missing",
                             "source": "firmware", "detail": "站点表缺 sid%d" % sid})
            continue
        p = bridge_pos.get(sid)
        if p is None:
            critical.append({"sid": sid, "station": name, "field": "missing",
                             "source": "bridge STATION_POS_MM", "detail": "桥镜像缺 sid%d" % sid})
        else:
            for field, key in (("x", "x"), ("y", "y")):
                if _neq(f[key], p[key]):
                    critical.append({"sid": sid, "station": name, "field": field,
                                     "source": "bridge STATION_POS_MM",
                                     "firmware": f[key], "other": p[key]})
        if sid not in bridge_hdg:
            critical.append({"sid": sid, "station": name, "field": "heading",
                             "source": "bridge STATION_ARRIVAL_HEADING_DEG",
                             "detail": "桥镜像缺 sid%d 航向" % sid})
        elif _neq(f["h"], bridge_hdg[sid]):
            critical.append({"sid": sid, "station": name, "field": "heading",
                             "source": "bridge STATION_ARRIVAL_HEADING_DEG",
                             "firmware": f["h"], "other": bridge_hdg[sid]})
        for src_name, src_vals in (("docs/规范", doc_spec), ("docs/跑图方案 §6.1", doc_runmap)):
            if src_name in doc_errors:      # 该 docs 源整体不可解析：由 doc_errors 统一 WARN
                continue
            d = src_vals.get(sid)
            if d is None:
                docs.append({"sid": sid, "station": name, "field": "missing", "source": src_name,
                             "detail": "%s 缺 sid%d" % (src_name, sid)})
                continue
            for field, key in (("x", "x"), ("y", "y"), ("heading", "h")):
                if _neq(f[key], d[key]):
                    docs.append({"sid": sid, "station": name, "field": field,
                                 "source": src_name, "firmware": f[key], "other": d[key]})
    return critical, docs, sources


def evaluate(fw, bridge_pos, bridge_hdg, doc_spec, doc_runmap, strict_docs=False, doc_errors=None):
    critical, docs, sources = compare(fw, bridge_pos, bridge_hdg, doc_spec, doc_runmap, doc_errors)
    doc_errors = doc_errors or {}
    failed = bool(critical) or (strict_docs and (bool(docs) or bool(doc_errors)))
    return {
        "ok": not failed,
        "critical": critical,
        "docs": docs,
        "doc_errors": doc_errors,
        "docs_strict": bool(strict_docs),
        "sources": sources,
    }


_FIELD_LABEL = {"x": "x_mm", "y": "y_mm", "heading": "heading_deg"}


def _field_name(f):
    return _FIELD_LABEL.get(f, f)


def _fmt(v):
    if isinstance(v, float) and abs(v - round(v)) < 1e-9:
        return "%d" % int(round(v))
    return ("%g" % v) if isinstance(v, float) else str(v)


def _load_doc_source(parser, path, label, rel, errors):
    """docs 副本是只读镜像：读取/解析/行数不齐一律记 WARN（doc_errors），
    不让文档格式变化把整次校验变成 ENV 失败（要求：doc 变化要 WARN 而非 crash）。"""
    try:
        vals = parser(_read(path))
    except ParseError as exc:
        errors[label] = str(exc)
        return {}
    if len(vals) != 6:
        errors[label] = "%s 只解析到 %d 行站点（期望 6 行；docs 格式可能已变化）" % (rel, len(vals))
        return {}
    return vals


def run_repo(repo_root, strict_docs=False):
    def p(rel):
        return os.path.join(repo_root, rel)

    fw_text = _read(p(FW_STATIONS))
    fw, fw_line = parse_firmware_st(fw_text)
    bridge_pos, bridge_hdg = parse_bridge_params(_read(p(BRIDGE_PARAMS)))
    doc_errors = {}
    doc_spec = _load_doc_source(parse_doc_spec_table, p(DOC_SPEC), "docs/规范",
                                _rel(p(DOC_SPEC), repo_root), doc_errors)
    doc_runmap = _load_doc_source(parse_doc_runmap_coarse, p(DOC_RUNMAP), "docs/跑图方案 §6.1",
                                  _rel(p(DOC_RUNMAP), repo_root), doc_errors)
    res = evaluate(fw, bridge_pos, bridge_hdg, doc_spec, doc_runmap, strict_docs=strict_docs,
                   doc_errors=doc_errors)
    res["paths"] = {
        "firmware": _rel(p(FW_STATIONS), repo_root), "firmware_line": fw_line,
        "bridge": _rel(p(BRIDGE_PARAMS), repo_root),
        "docs_spec": _rel(p(DOC_SPEC), repo_root),
        "docs_runmap": _rel(p(DOC_RUNMAP), repo_root),
    }
    return res


def print_human(res):
    paths = res["paths"]
    print("== 站点位置事实表一致性（只读）==")
    print("固件站点表   : %s:%d（6 站）" % (paths["firmware"], paths["firmware_line"]))
    print("桥镜像       : %s（STATION_POS_MM / STATION_ARRIVAL_HEADING_DEG）" % paths["bridge"])
    print("docs 规范    : %s" % paths["docs_spec"])
    print("docs 跑图方案: %s（§6.1 粗站点引用）" % paths["docs_runmap"])
    print()
    if res["critical"]:
        print("[FAIL] 固件 ↔ 桥镜像不一致（必须修复）:")
        for m in res["critical"]:
            print("  - %s sid%d %s: 固件=%s  桥=%s  [%s]"
                  % (m.get("station"), m.get("sid"), _field_name(m.get("field")),
                     _fmt(m.get("firmware", m.get("detail", "?"))),
                     _fmt(m.get("other", "-")), m.get("source")))
    else:
        print("[OK] 固件 ↔ 桥镜像: 6 站位置/航向全部一致")
    tag = "[FAIL]" if res["docs_strict"] else "[WARN]"
    for label, msg in res.get("doc_errors", {}).items():
        print("%s %s 不可解析/格式变化（跳过逐值对比）: %s" % (tag, label, msg))
    if res["docs"]:
        print("%s docs 副本与固件不一致（%d 处；当前 docs 有意冻结，默认 WARN）:"
              % (tag, len(res["docs"])))
        for m in res["docs"]:
            print("  - %s sid%d %s: 固件=%s  docs=%s  [%s]"
                  % (m.get("station"), m.get("sid"), _field_name(m.get("field")),
                     _fmt(m.get("firmware", m.get("detail", "?"))),
                     _fmt(m.get("other", "-")), m.get("source")))
        print("  文档解冻并修正后，用 --strict-docs 把这些升为 FAIL。")
    elif not res.get("doc_errors"):
        print("[OK] docs 副本: 与固件一致")
    print()
    if res["ok"]:
        print("结果: PASS（critical=0, docs_warn=%d, docs_parse_warn=%d）"
              % (len(res["docs"]), len(res.get("doc_errors", {}))))
    else:
        print("结果: FAIL（critical=%d, docs=%d, docs_parse_errors=%d）"
              % (len(res["critical"]), len(res["docs"]), len(res.get("doc_errors", {}))))


# ── selftest（合成样本；不读仓库）──────────────────────────────────────
def _sample_fw_text():
    return """
static const route_station_t ST[ROUTE_ST_COUNT] = {
    {2250.0f,  150.0f, 180.0f},   // 0 启停区1
    {2250.0f, 2250.0f, 180.0f},   // 1 启停区2
    {2200.0f, 1200.0f,  90.0f},   // 2 二维码
    {1200.0f,  180.0f, 180.0f},   // 3 原料区
    {1200.0f, 2050.0f,   0.0f},   // 4 粗加工
    { 350.0f, 1200.0f,  90.0f},   // 5 暂存区
};
"""


def _sample_params_text(pos_y4=2050, hdg2=90):
    lines = [
        "ZONES = {1: {'x': 2250, 'y': 150}}",
        "STATION_POS_MM = {",
        "    0: (2250.0, 150.0), 1: (2250.0, 2250.0), 2: (2050.0, 1200.0),",
        "    3: (1200.0, 350.0), 4: (1200.0, %s), 5: (350.0, 1200.0)," % pos_y4,
        "}",
        "STATION_ARRIVAL_HEADING_DEG = {",
        "    0: 180.0, 1: 180.0, 2: %s, 3: 180.0, 4: 0.0, 5: 90.0," % hdg2,
        "}",
    ]
    return "\n".join(lines)


def _sample_spec_text(y4=2050, x5=350):
    return """
### 站点表（唯一来源：固件 Chassis_Stations.cpp 的 static 表）
| ID | 站点 | 停靠点 mm | 到站航向 ° |
|---|---|---|---|
| 0 | 启停区1 | (2250, 150) | 180 |
| 1 | 启停区2 | (2250, 2250) | 180 |
| 2 | 二维码 | (2050, 1200) | 90 |
| 3 | 原料区 | (1200, 350) | 180 |
| 4 | 粗加工 | (1200, %d) | 0 |
| 5 | 暂存区 | (%d, 1200) | 90 |
""" % (y4, x5)


def _sample_runmap_text(y4=2050, x5=350):
    return ("> **层级口径**：固件站点表是**每区一个粗站点**——启停区1 (2250,150) yaw 180、"
            "启停区2 (2250,2250) yaw 180、\n"
            "> 二维码 (2050,1200) yaw 90、原料 (1200,350) yaw 180、粗加工 (1200,%d) yaw 0、"
            "暂存 (%d,1200) yaw 90\n" % (y4, x5))


def selftest():
    checks = []

    def check(name, cond, detail=""):
        checks.append((name, bool(cond), detail))

    # 1) 固件站点表解析
    fw, _ = parse_firmware_st(_sample_fw_text())
    check("站点表解析 6 站", len(fw) == 6 and fw[4]["y"] == 2050 and fw[5]["x"] == 350,
          "len=%d sid4.y=%s sid5.x=%s" % (len(fw), fw.get(4, {}).get("y"), fw.get(5, {}).get("x")))

    # 2) 桥 params 解析（AST 字面量）
    bp, bh = parse_bridge_params(_sample_params_text())
    check("params AST 解析", len(bp) == 6 and len(bh) == 6 and bp[4]["y"] == 2050 and bh[2] == 90)

    # 3) docs 解析
    ds = parse_doc_spec_table(_sample_spec_text())
    dr = parse_doc_runmap_coarse(_sample_runmap_text())
    check("docs 规范表解析", len(ds) == 6 and ds[4]["y"] == 2050)
    check("docs 跑图方案引用解析", len(dr) == 6 and dr[5]["x"] == 350)

    # 4) 全一致 → ok
    res = evaluate(fw, bp, bh, ds, dr)
    check("全一致 → ok", res["ok"] and not res["critical"] and not res["docs"])

    # 5) 固件↔桥不一致 → FAIL
    bp2 = {k: dict(v) for k, v in bp.items()}
    bp2[4]["y"] = 2100
    res = evaluate(fw, bp2, bh, ds, dr)
    check("固件↔桥不一致 → FAIL", (not res["ok"]) and len(res["critical"]) == 1
          and res["critical"][0]["field"] == "y")

    # 6) docs 不一致 → 默认 WARN 不 FAIL；--strict-docs 则 FAIL
    ds2 = dict(ds)
    ds2[5] = dict(ds2[5])
    ds2[5]["x"] = 260
    res = evaluate(fw, bp, bh, ds2, dr)
    check("docs 不一致 → 默认 WARN(ok)", res["ok"] and len(res["docs"]) == 1)
    res = evaluate(fw, bp, bh, ds2, dr, strict_docs=True)
    check("docs 不一致 + strict → FAIL", (not res["ok"]) and res["docs_strict"])

    # 7) 表行数错误 → ParseError（固件是唯一权威，缺行必须 ENV 失败，不能静默）
    try:
        parse_firmware_st("static const route_station_t ST[ROUTE_ST_COUNT] = {\n"
                             "    {2250.0f, 150.0f, 180.0f},\n};")
        bad_parse = False
    except ParseError:
        bad_parse = True
    check("站点表行数不全 → ParseError", bad_parse)

    # 8) docs 格式变化 → 宽松解析不抛异常、不 crash（行数不齐由调用方 WARN）
    ds_bad = parse_doc_spec_table("### 站点表\n\n| 站点 | 停靠点 |\n\n格式已变化。\n")
    check("docs 规范表格式变化 → 空解析不抛异常", ds_bad == {})
    dr_bad = parse_doc_runmap_coarse("没有任何站点引用的段落，格式已变化。")
    check("docs 跑图方案无匹配 → 空解析不抛异常", dr_bad == {})
    res = evaluate(fw, bp, bh, {}, {}, doc_errors={"docs/规范": "格式变化"})
    check("docs 不可解析 → 默认 WARN(ok)", res["ok"] and bool(res["doc_errors"]))
    res = evaluate(fw, bp, bh, {}, {}, strict_docs=True, doc_errors={"docs/规范": "格式变化"})
    check("docs 不可解析 + strict → FAIL", (not res["ok"]) and res["docs_strict"])

    bad = [c for c in checks if not c[1]]
    for name, ok, detail in checks:
        print("[%s] %s%s" % ("PASS" if ok else "FAIL", name,
                             ("  (" + detail + ")") if (detail and not ok) else ""))
    print()
    print("== selftest：%d/%d PASS ==" % (len(checks) - len(bad), len(checks)))
    return 0 if not bad else 1


def _setup_stdio():
    """Windows 控制台默认 GBK，输出中文/箭头会 UnicodeEncodeError；统一成 UTF-8。"""
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            pass


def main(argv=None):
    _setup_stdio()
    ap = argparse.ArgumentParser(description="站点位置事实表只读一致性校验（单源方案 A）")
    ap.add_argument("--selftest", action="store_true", help="合成样本自证（不读仓库）")
    ap.add_argument("--json", action="store_true", help="输出 JSON（仍按同一退出码）")
    ap.add_argument("--strict-docs", action="store_true",
                    help="docs 副本不一致也判 FAIL（文档解冻后使用）")
    ap.add_argument("--repo-root", default=REPO, help="仓库根目录（默认脚本所在目录的上一级）")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    try:
        res = run_repo(args.repo_root, strict_docs=args.strict_docs)
    except ParseError as exc:
        if args.json:
            print(json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False, indent=2))
        else:
            print("[ENV] 解析失败: %s" % exc)
        return 2
    except Exception as exc:      # 关键口径解析的意外异常也归 ENV（不抛 traceback）
        if args.json:
            print(json.dumps({"ok": False, "error": "%s: %s" % (type(exc).__name__, exc)},
                             ensure_ascii=False, indent=2))
        else:
            print("[ENV] 解析失败: %s: %s" % (type(exc).__name__, exc))
        return 2

    if args.json:
        print(json.dumps(res, ensure_ascii=False, indent=2, sort_keys=True))
    else:
        print_human(res)
    return 0 if res["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())