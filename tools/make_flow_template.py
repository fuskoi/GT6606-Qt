#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从样表生成空白模板：保留合并/样式，清空测次数据，表头改占位符。"""
import shutil
from openpyxl import load_workbook

SRC = r"c:\Users\78310\Downloads\流量报表.xls"
DST = r"d:\work\Github\GT6606-xunhuan\tools\flow_report_template.xlsx"

# 样表垂线数据行（测深号在这些行）与间隔行
LINE_ROWS = [7, 9, 11, 13, 15]
GAP_ROWS = [8, 10, 12, 14, 16]
# 垂线数据列（按样表）
DATA_COLS = [1, 2, 3, 4, 6, 7, 9, 10, 11, 12, 13, 14, 16, 17, 18, 20, 21, 23, 25, 26, 28, 30, 31, 32, 33, 34]


def clear_row_vals(ws, row, cols):
    for c in cols:
        ws.cell(row, c).value = None


def main():
    shutil.copyfile(SRC, DST)
    wb = load_workbook(DST)
    ws = wb["Sheet1"]

    ws["A1"] = (
        "{YEAR} 年        {STATION} 站流量及输沙率测验记载表      "
        "施测号数：流量{FLOW}     输沙率     单样水样   "
    )
    ws["A2"] = (
        "施测时间：{T_START}至{T_END}（平均   日   时    分）   "
        "计时方式：         天气：{WEATHER}          "
        "断面名称及位置：{SECTION}                       借用断面施测日期："
    )
    ws["A3"] = (
        "流速仪型号：{METER_MODEL}                       号码：{METER_NO}                     "
        "公式：{METER_FORMULA}                               "
        "出厂年份/最近检定年份：{METER_YEAR}                         一个信号转数：{METER_SIG}"
    )

    # 起点岸
    ws["A6"] = "起点岸"
    clear_row_vals(ws, 6, [4, 26, 28, 30, 31, 32, 33, 34])

    for r in LINE_ROWS + GAP_ROWS:
        clear_row_vals(ws, r, DATA_COLS)

    ws["A17"] = "终点岸"
    clear_row_vals(ws, 17, list(range(2, 40)))

    # 汇总数值格
    ws["A18"] = "断  面  流  量"
    ws["E18"] = "{FLOW_U}"
    ws["H18"] = "水    面    宽"
    ws["L18"] = "{WIDTH_U}"
    ws["O18"] = "水  面   比   降"
    ws["S18"] = "× 10-4"

    ws["A19"] = "水道断面面积"
    ws["E19"] = "{AREA_U}"
    ws["H19"] = "平  均  水  深"
    ws["L19"] = "{AVG_DEPTH_U}"
    ws["O19"] = "糙            率"
    ws["X19"] = "基  本"
    ws["AC19"] = "始：{WL}     终：{WL}     平均：{WL} m"

    ws["A20"] = "死  水  面  积"
    ws["E20"] = "m2"
    ws["H20"] = "最  大  水  深"
    ws["L20"] = "{MAX_DEPTH_U}"
    ws["O20"] = "断 面 输 沙 率"
    ws["S20"] = "kg/s"
    ws["X20"] = "测  流"
    ws["AC20"] = "始：      终：      平均："

    ws["A21"] = "平  均  流  速"
    ws["E21"] = "{AVG_VEL_U}"
    ws["H21"] = "相  应  水  位"
    ws["L21"] = "{WL_U}"
    ws["O21"] = "断面平均含沙量"
    ws["S21"] = "kg/m3"
    ws["X21"] = "上比降"
    ws["AC21"] = "始：{WL}     终：{WL}     平均：{WL} m"

    ws["A22"] = "最 大 测 点 流 速"
    ws["E22"] = "{MAX_VEL_U}"
    ws["H22"] = "垂线数/测点布置"
    ws["L22"] = "{N_LINES}"
    ws["O22"] = "相应单样含沙量"
    ws["S22"] = "kg/m3"
    ws["X22"] = "下比降"
    ws["AC22"] = "始：      终：      平均："
    ws["A23"] = "测验整编人员："

    wb.save(DST)
    print("wrote", DST)


if __name__ == "__main__":
    main()
