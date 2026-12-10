#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Generate 缆道自动控制软件 TLR2.3 软件版本说明.docx
对齐 gudingCeliu 版本说明：封面表、Heading 样式、真正目录域（Word 左侧导航可识别）。
"""
from docx import Document
from docx.shared import Pt, Cm, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_LINE_SPACING
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.oxml.ns import qn
from docx.oxml import OxmlElement
import copy
import os

REF = r"d:\weixinTemp\xwechat_files\wxid_8zz9cnmd2usk22_8911\msg\file\2026-12\gudingCeliu_gt6606_软件版本说明_V1.0(1).docx"
OUT = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "docs",
    "缆道自动控制软件_软件版本说明_TLR2.3.docx",
)


def set_run_font(run, size=12, bold=False, name_cn="宋体", name_en="Times New Roman"):
    run.bold = bold
    run.font.size = Pt(size)
    run.font.name = name_en
    r = run._element
    rPr = r.get_or_add_rPr()
    rFonts = rPr.get_or_add_rFonts()
    rFonts.set(qn("w:ascii"), name_en)
    rFonts.set(qn("w:hAnsi"), name_en)
    rFonts.set(qn("w:eastAsia"), name_cn)


def shade_cell(cell, fill="D9E2F3"):
    tc = cell._tc
    tcPr = tc.get_or_add_tcPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear")
    shd.set(qn("w:color"), "auto")
    shd.set(qn("w:fill"), fill)
    tcPr.append(shd)


def set_table_borders(table):
    tbl = table._tbl
    tblPr = tbl.tblPr if tbl.tblPr is not None else OxmlElement("w:tblPr")
    if tbl.tblPr is None:
        tbl.insert(0, tblPr)
    borders = OxmlElement("w:tblBorders")
    for edge in ("top", "left", "bottom", "right", "insideH", "insideV"):
        el = OxmlElement(f"w:{edge}")
        el.set(qn("w:val"), "single")
        el.set(qn("w:sz"), "8")
        el.set(qn("w:space"), "0")
        el.set(qn("w:color"), "000000")
        borders.append(el)
    # replace existing borders if any
    old = tblPr.find(qn("w:tblBorders"))
    if old is not None:
        tblPr.remove(old)
    tblPr.append(borders)


def set_cell(cell, text, bold=False, size=10.5, center=False, header=False):
    cell.text = ""
    p = cell.paragraphs[0]
    if center:
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_before = Pt(2)
    p.paragraph_format.space_after = Pt(2)
    run = p.add_run(text)
    set_run_font(run, size=size, bold=bold or header, name_cn="宋体")
    if header:
        shade_cell(cell, "D6E3F8")


def add_kv_table(doc, rows):
    table = doc.add_table(rows=len(rows), cols=2)
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    set_table_borders(table)
    for i, (k, v) in enumerate(rows):
        header = i == 0
        set_cell(table.rows[i].cells[0], k, bold=True, header=header, center=header)
        set_cell(table.rows[i].cells[1], v, bold=header, header=header, center=header)
        table.rows[i].cells[0].width = Cm(3.8)
        table.rows[i].cells[1].width = Cm(12.2)
    doc.add_paragraph()
    return table


def add_grid_table(doc, headers, rows):
    table = doc.add_table(rows=1 + len(rows), cols=len(headers))
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    set_table_borders(table)
    for j, h in enumerate(headers):
        set_cell(table.rows[0].cells[j], h, header=True, center=True)
    for i, row in enumerate(rows):
        for j, val in enumerate(row):
            set_cell(table.rows[i + 1].cells[j], val)
    doc.add_paragraph()
    return table


def add_normal(doc, text, size=12, first_line=True):
    p = doc.add_paragraph()
    p.style = doc.styles["Normal"]
    pf = p.paragraph_format
    pf.line_spacing_rule = WD_LINE_SPACING.ONE_POINT_FIVE
    pf.space_after = Pt(6)
    if first_line:
        pf.first_line_indent = Cm(0.74)
    run = p.add_run(text)
    set_run_font(run, size=size, name_cn="宋体")
    return p


def add_h(doc, text, level=1):
    style = {1: "Heading 1", 2: "Heading 2", 3: "Heading 3"}[level]
    p = doc.add_paragraph(text, style=style)
    # ensure east-asia font on heading runs
    for run in p.runs:
        set_run_font(
            run,
            size=16 if level == 1 else (14 if level == 2 else 12),
            bold=True,
            name_cn="黑体" if level <= 2 else "宋体",
            name_en="Arial",
        )
    return p


def add_toc(doc):
    """Insert a TOC field. User must Update Field once in Word (or open in Word and refresh)."""
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.LEFT
    run = p.add_run()
    # begin
    fld_begin = OxmlElement("w:fldChar")
    fld_begin.set(qn("w:fldCharType"), "begin")
    run._r.append(fld_begin)

    run2 = p.add_run()
    instr = OxmlElement("w:instrText")
    instr.set(qn("xml:space"), "preserve")
    instr.text = ' TOC \\o "1-3" \\h \\z \\u '
    run2._r.append(instr)

    run3 = p.add_run()
    fld_sep = OxmlElement("w:fldChar")
    fld_sep.set(qn("w:fldCharType"), "separate")
    run3._r.append(fld_sep)

    run4 = p.add_run("目录")
    set_run_font(run4, size=10.5, name_cn="宋体")

    run5 = p.add_run()
    fld_end = OxmlElement("w:fldChar")
    fld_end.set(qn("w:fldCharType"), "end")
    run5._r.append(fld_end)

    # also add a paragraph labeled 目录 as Heading? Reference uses toc 1 style for "目录"
    return p


def configure_styles(doc):
    # Normal
    normal = doc.styles["Normal"]
    normal.font.name = "Times New Roman"
    normal.font.size = Pt(12)
    normal._element.rPr.rFonts.set(qn("w:eastAsia"), "宋体")

    for name, size, cn in [
        ("Heading 1", 16, "黑体"),
        ("Heading 2", 14, "黑体"),
        ("Heading 3", 12, "黑体"),
    ]:
        st = doc.styles[name]
        st.font.bold = True
        st.font.size = Pt(size)
        st.font.color.rgb = RGBColor(0, 0, 0)
        st.font.name = "Arial"
        st._element.rPr.rFonts.set(qn("w:eastAsia"), cn)


def clear_body(doc):
    body = doc.element.body
    for child in list(body):
        if child.tag.endswith("sectPr"):
            continue
        body.remove(child)


def main():
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    # 用空白模板（自带 Table Grid / Heading 样式），格式按参考文档对齐
    doc = Document()
    configure_styles(doc)

    section = doc.sections[0]
    section.top_margin = Cm(2.54)
    section.bottom_margin = Cm(2.54)
    section.left_margin = Cm(2.8)
    section.right_margin = Cm(2.8)

    # 封面标题：Heading 1（进入左侧导航）
    p = doc.add_paragraph("缆道自动控制软件\n软件版本说明", style="Heading 1")
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    for run in p.runs:
        set_run_font(run, size=22, bold=True, name_cn="黑体", name_en="Arial")

    add_kv_table(
        doc,
        [
            ("项目", "内容"),
            ("文档编号", "SW-LDZK-TLR23-VS"),
            ("适用软件", "缆道自动控制软件（TLR2.3）"),
            ("生效日期", "2026-12-09"),
            ("文件状态", "V1.0 · 正式发布"),
            ("密级", "内部资料"),
            ("研制单位", "天宇利水信息技术成都有限公司"),
        ],
    )

    # 目录标题 + TOC 域
    toc_title = doc.add_paragraph("目录", style="Heading 1")
    for run in toc_title.runs:
        set_run_font(run, size=16, bold=True, name_cn="黑体")
    add_toc(doc)

    # 文档信息（参考里是 Normal 加粗段名，这里用 Heading 2 方便导航）
    add_h(doc, "文档信息", level=2)
    add_kv_table(
        doc,
        [
            ("项目", "内容"),
            ("文档名称", "缆道自动控制软件软件版本说明"),
            ("文档编号", "SW-LDZK-TLR23-VS"),
            ("版本号", "V1.0"),
            ("文件状态", "正式发布"),
            ("生效日期", "2026-12-09"),
            ("适用软件", "缆道自动控制软件 TLR2.3"),
            ("密级", "内部资料"),
            ("编制", ""),
            ("审核", ""),
            ("批准", ""),
        ],
    )

    add_h(doc, "修订记录", level=2)
    add_grid_table(
        doc,
        ["版本", "日期", "修订说明", "编制"],
        [["V1.0", "2026-12-09", "首次发布，形成缆道自动控制软件 TLR2.3 完整版本说明", ""]],
    )

    add_h(doc, "1 目的", level=2)
    add_normal(
        doc,
        "本文件用于说明缆道自动控制软件 TLR2.3 的基本信息、主要功能、通信规约、数据持久化方式、部署文件及受控要求，为软件交付、现场配置、版本核对和后续维护提供统一依据。",
    )

    add_h(doc, "2 适用范围", level=2)
    add_normal(
        doc,
        "本文件适用于缆道自动控制软件的交付验收、参数配置、通信联调、故障分析和版本升级。"
        "软件面向水文缆道自动测流场景，支持水位采集、水平/垂直运动控制、传统转子测速、"
        "自动/手动测流流程、多平台数据上报和历史数据管理。本说明仅描述软件能力，不涉及硬件选型与接线说明。",
    )

    add_h(doc, "3 引用文件", level=2)
    add_normal(doc, "《DB51/T 2997 四川省水文遥测系统通信协议》", first_line=False)
    add_normal(doc, "《SL 651-2014 水文监测数据通信规约》", first_line=False)
    add_normal(doc, "《2023.AMS 四川测流设备操控规约》", first_line=False)

    add_h(doc, "4 术语和定义", level=2)
    add_grid_table(
        doc,
        ["术语", "定义"],
        [
            ["RTU", "测站侧人机交互与对外通信主程序"],
            ["DRIVE", "缆道控制侧运动控制与本地测流执行程序"],
            ["DB51", "四川省水文遥测系统采用的通信规约"],
            ["SL651", "水文监测数据通信规约 SL 651-2014"],
            ["AMS", "四川测流设备操控规约文本协议"],
            ["传统转子", "接触式转子流速仪测速方式"],
        ],
    )

    add_h(doc, "5 软件版本信息", level=2)
    add_kv_table(
        doc,
        [
            ("项目", "内容"),
            ("软件名称", "缆道自动控制软件"),
            ("软件版本", "TLR2.3"),
            ("研制单位", "天宇利水信息技术成都有限公司"),
            ("可执行文件", "xunhuan_gt6606（RTU 界面）、xunhuan_drive（控制主机）"),
            ("软件平台", "Linux ARM 嵌入式平台"),
            ("界面设计分辨率", "1024 × 600（支持 1280 × 800 等比缩放）"),
            ("测流引擎", "简化测流状态机（传统转子）/ 可选原自动测流状态机"),
            ("启动方式", "随设备出厂烧录，上电后按启动脚本自启动"),
        ],
    )

    add_h(doc, "6 主要功能与更新", level=2)
    add_h(doc, "6.1 界面与交互", level=3)
    add_normal(doc, "提供首页状态、功能菜单、自动测流、手动控制、传感器、配置文件和系统页面。")
    add_normal(doc, "顶栏集中显示测站、控制主机、中心、四川业务和时钟等链路状态。")
    add_normal(doc, "支持触屏数字键盘输入、自动息屏与触摸唤醒。")

    add_h(doc, "6.2 运动与测流控制", level=3)
    add_normal(doc, "支持水平运动与铅鱼升降控制，支持手动控制和自动测流流程。")
    add_normal(doc, "支持传统转子测速。")
    add_normal(doc, "支持测深垂线、多点测速、暂停/继续和测量结果本地展示。")

    add_h(doc, "6.3 通信与规约", level=3)
    add_normal(doc, "支持 SL 651-2014 扩展协议与四川 AMS/DB51 相关上报。")
    add_normal(doc, "支持 RTU 与控制主机应用层直连通信及心跳保活。")
    add_normal(doc, "支持中心平台和四川平台双通道配置，支持断线重连后继续上报。")

    add_h(doc, "6.4 故障与可靠性", level=3)
    add_normal(doc, "设备与链路状态实时监控，异常状态可在界面提示。")
    add_normal(doc, "支持看门狗与异常恢复策略，保障长时间无人值守运行。")

    add_h(doc, "6.5 数据导出与持久化", level=3)
    add_normal(doc, "支持断面、缆道、测流参数和运行日志的本地保存。")
    add_normal(doc, "支持测量过程数据与结果数据持久化，升级后可按备份策略恢复配置。")

    add_h(doc, "7 通信规约说明", level=2)
    add_h(doc, "7.1 对外通信", level=3)
    add_grid_table(
        doc,
        ["通道", "用途", "说明"],
        [
            ["中心 TCP", "测站数据上报", "按 SL651/扩展协议向中心服务器上报"],
            ["四川 AMS", "测流操控与上报", "支持站码、行进报告及测流相关指令/报文"],
            ["RTU↔DRIVE", "站内控制链路", "本地 TCP 直连，传输状态、控制和测流结果"],
        ],
    )

    add_h(doc, "7.2 主要上报内容", level=3)
    add_grid_table(
        doc,
        ["内容", "说明"],
        [
            ["基本状态", "水位、位置、电压、限位和运行状态"],
            ["转子测速结果", "传统转子计数/流速及测点信息"],
            ["流量与过程数据", "按测流方案形成的断面测流结果"],
        ],
    )

    add_h(doc, "8 数据与持久化", level=2)
    add_grid_table(
        doc,
        ["文件", "用途", "保存要求"],
        [
            ["tyls.conf_rtu", "RTU 站码、串口、服务器和通信参数", "升级前备份"],
            ["tyls.conf_drive", "控制主机串口、电机、测流和通信参数", "升级前备份"],
            ["duanmian*.data / 断面相关文件", "断面与测流方案参数", "升级前备份"],
            ["landao.data", "缆道几何与运行参数", "升级前备份"],
            ["log.lg / 运行日志", "运行与故障诊断记录", "按现场策略归档"],
            ["recent.data / 过程数据", "近期测量过程数据", "按现场策略归档"],
        ],
    )
    add_normal(doc, "现场修改站码、服务器地址、断面和测流参数后，应以实际配置文件内容为准，并保留变更记录。")

    add_h(doc, "9 配置与部署文件清单", level=2)
    add_normal(doc, "软件部署目录应至少包含以下文件：", first_line=False)
    for line in [
        "xunhuan_gt6606：RTU 可执行程序；",
        "run_xunhuan.sh：RTU 运行环境与启动脚本；",
        "tyls.conf_rtu：RTU 配置文件；",
        "xunhuan_drive：控制主机可执行程序；",
        "tyls.conf_drive：控制主机配置文件；",
        "断面/缆道相关数据文件：按现场测站配置部署。",
    ]:
        add_normal(doc, line, first_line=False)
    add_normal(
        doc,
        "程序可配置为开机自启。升级前应备份配置、断面、缆道和历史数据；升级后核对软件版本、站码、服务器地址、测流参数和通信链路状态。",
    )

    add_h(doc, "10 受控与变更要求", level=2)
    for line in [
        "本文件为受控文件，未经授权不得擅自修改。",
        "软件功能、通信规约、配置项或数据格式发生变化时，应同步修订本文件并更新版本号。",
        "修订后的软件应完成编译、配置核对和通信回归，并保留相应记录。",
        "打印件视为非受控副本，使用时应核对是否为最新版本。",
        "本文件结束。",
    ]:
        add_normal(doc, line)

    doc.save(OUT)
    print("OK", OUT)


if __name__ == "__main__":
    main()
