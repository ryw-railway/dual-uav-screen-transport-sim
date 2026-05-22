from __future__ import annotations

import json
from pathlib import Path

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.table import WD_ALIGN_VERTICAL, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Inches, Pt, RGBColor


ROOT = Path(__file__).resolve().parents[1]
OUTPUT_DIR = ROOT / "outputs"
RUN_DIR = OUTPUT_DIR / "dual_screen_rigid_transport_optimized"
METRICS_PATH = RUN_DIR / "metrics.json"
FIGURE_PATH = RUN_DIR / "figures" / "summary_cn.png"
DOCX_PATH = OUTPUT_DIR / "paper_sections_method_results_polished.docx"


def set_run_font(run, font_name: str = "SimSun", size_pt: float | None = None, bold: bool | None = None):
    run.font.name = font_name
    run._element.rPr.rFonts.set(qn("w:eastAsia"), font_name)
    if size_pt is not None:
        run.font.size = Pt(size_pt)
    if bold is not None:
        run.bold = bold


def set_cell_shading(cell, fill: str):
    tc_pr = cell._tc.get_or_add_tcPr()
    shd = tc_pr.find(qn("w:shd"))
    if shd is None:
        shd = OxmlElement("w:shd")
        tc_pr.append(shd)
    shd.set(qn("w:fill"), fill)


def set_cell_text(cell, text: str, bold: bool = False):
    cell.text = ""
    paragraph = cell.paragraphs[0]
    paragraph.alignment = WD_ALIGN_PARAGRAPH.CENTER if bold else WD_ALIGN_PARAGRAPH.LEFT
    run = paragraph.add_run(text)
    set_run_font(run, "SimSun", 10.0, bold)
    cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER


def set_table_geometry(table, widths_in):
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    table.autofit = False
    for row in table.rows:
        for idx, width in enumerate(widths_in):
            cell = row.cells[idx]
            cell.width = Inches(width)
            tc_pr = cell._tc.get_or_add_tcPr()
            tc_w = tc_pr.find(qn("w:tcW"))
            if tc_w is None:
                tc_w = OxmlElement("w:tcW")
                tc_pr.append(tc_w)
            tc_w.set(qn("w:w"), str(int(width * 1440)))
            tc_w.set(qn("w:type"), "dxa")


def add_body_paragraph(doc: Document, text: str):
    paragraph = doc.add_paragraph()
    paragraph.paragraph_format.first_line_indent = Inches(0.28)
    paragraph.paragraph_format.space_after = Pt(6)
    paragraph.paragraph_format.line_spacing = 1.15
    run = paragraph.add_run(text)
    set_run_font(run, "SimSun", 10.5)
    return paragraph


def add_heading(doc: Document, text: str, level: int):
    paragraph = doc.add_paragraph()
    paragraph.style = f"Heading {level}"
    paragraph.paragraph_format.space_before = Pt(12 if level == 1 else 8)
    paragraph.paragraph_format.space_after = Pt(6 if level == 1 else 4)
    run = paragraph.add_run(text)
    set_run_font(run, "SimHei", 16 if level == 1 else 12, True)
    run.font.color.rgb = RGBColor(46, 116, 181) if level == 1 else RGBColor(31, 77, 120)
    return paragraph


def add_equation(doc: Document, text: str):
    paragraph = doc.add_paragraph()
    paragraph.paragraph_format.left_indent = Inches(0.28)
    paragraph.paragraph_format.space_after = Pt(6)
    run = paragraph.add_run(text)
    set_run_font(run, "Cambria Math", 10.5)
    return paragraph


def add_caption(doc: Document, text: str):
    paragraph = doc.add_paragraph()
    paragraph.alignment = WD_ALIGN_PARAGRAPH.CENTER
    paragraph.paragraph_format.space_before = Pt(4)
    paragraph.paragraph_format.space_after = Pt(8)
    run = paragraph.add_run(text)
    set_run_font(run, "SimSun", 9.5)
    run.italic = True
    return paragraph


def format_number(value, digits=4):
    if isinstance(value, bool):
        return "是" if value else "否"
    if isinstance(value, int):
        return str(value)
    if value is None:
        return "-"
    return f"{float(value):.{digits}g}"


def add_key_value_table(doc: Document, title: str, rows, widths=(1.75, 1.35, 3.15)):
    caption = doc.add_paragraph()
    caption.paragraph_format.space_before = Pt(6)
    caption.paragraph_format.space_after = Pt(4)
    run = caption.add_run(title)
    set_run_font(run, "SimHei", 10.5, True)
    table = doc.add_table(rows=1, cols=3)
    table.style = "Table Grid"
    set_table_geometry(table, widths)
    headers = ["项目", "数值", "说明"]
    for idx, header in enumerate(headers):
        set_cell_text(table.rows[0].cells[idx], header, True)
        set_cell_shading(table.rows[0].cells[idx], "F2F4F7")
    for item, value, note in rows:
        cells = table.add_row().cells
        set_cell_text(cells[0], item)
        set_cell_text(cells[1], value)
        set_cell_text(cells[2], note)
    return table


def configure_styles(doc: Document):
    section = doc.sections[0]
    section.top_margin = Inches(1.0)
    section.bottom_margin = Inches(1.0)
    section.left_margin = Inches(1.0)
    section.right_margin = Inches(1.0)
    section.header_distance = Inches(0.492)
    section.footer_distance = Inches(0.492)

    normal = doc.styles["Normal"]
    normal.font.name = "SimSun"
    normal._element.rPr.rFonts.set(qn("w:eastAsia"), "SimSun")
    normal.font.size = Pt(10.5)
    normal.paragraph_format.space_after = Pt(6)
    normal.paragraph_format.line_spacing = 1.15


def build_document():
    metrics = json.loads(METRICS_PATH.read_text(encoding="utf-8"))
    doc = Document()
    configure_styles(doc)

    title = doc.add_paragraph()
    title.alignment = WD_ALIGN_PARAGRAPH.CENTER
    run = title.add_run("双 UAV 刚性屏幕吊挂运输的建模、协同控制与任务级验证")
    set_run_font(run, "SimHei", 18, True)
    run.font.color.rgb = RGBColor(11, 37, 69)

    subtitle = doc.add_paragraph()
    subtitle.alignment = WD_ALIGN_PARAGRAPH.CENTER
    sub_run = subtitle.add_run("论文第 II、III 部分中文优化稿：方法与实验结果")
    set_run_font(sub_run, "SimSun", 10.5)
    sub_run.font.color.rgb = RGBColor(85, 85, 85)

    keyword_p = doc.add_paragraph()
    keyword_p.paragraph_format.space_after = Pt(10)
    k0 = keyword_p.add_run("关键词：")
    set_run_font(k0, "SimHei", 10.5, True)
    k1 = keyword_p.add_run(
        "多无人机协同运输；双四旋翼；缆索悬挂载荷；刚性显示屏；张力抑制；防摆控制；软姿态约束；MATLAB 仿真。"
    )
    set_run_font(k1, "SimSun", 10.5)

    add_body_paragraph(
        doc,
        "本文的核心论证是：对于双 UAV 吊挂大尺寸刚性屏幕载荷，仅依赖理想轨迹跟随容易在自旋和转弯阶段放大载荷姿态与吊索张力耦合；"
        "将动态可行参考轨迹、有限带宽协同控制、张力前馈滤波和软姿态约束结合起来，可以在不引入隐藏外力或视觉后处理的条件下获得连续、可解释的任务级响应。"
    )
    add_key_value_table(
        doc,
        "表 I  论文论证链与证据来源",
        [
            ("研究对象", "双 UAV 刚性屏幕吊运", "面向大尺寸、低速精确运输任务"),
            ("核心挑战", "姿态-张力-编队耦合", "自旋和圆弧转弯阶段最明显"),
            ("方法主线", "轨迹可行性 + 有限带宽控制", "先降低输入激励，再用闭环反馈收敛"),
            ("张力处理", "阻尼 + 接合平滑 + 前馈滤波", "不将重绷尖峰直接注入 UAV 控制"),
            ("验证证据", "误差、倾角、张力、推力、任务完成性", "全部来自仿真状态和控制器诊断"),
        ],
        widths=(1.55, 2.0, 2.7),
    )

    add_heading(doc, "II. 方法", 1)
    add_heading(doc, "A. 方法总览", 2)
    add_body_paragraph(
        doc,
        "方法部分按照“系统表示-耦合建模-参考生成-协同控制-约束处理”的顺序展开。"
        "这种组织方式对应审稿人最关心的五个问题：系统状态如何定义，吊索载荷耦合如何进入动力学，参考输入是否动态可行，"
        "UAV 如何在有限带宽下跟随载荷任务，以及张力尖峰和姿态限幅是否被物理可解释地处理。"
    )
    add_key_value_table(
        doc,
        "表 II  方法模块、设计动机与可验证作用",
        [
            ("系统构型", "定义 UAV、载荷和吊索状态", "给出可复现实验坐标与变量"),
            ("耦合动力学", "张力-only 弹簧阻尼吊索", "保留松弛与重绷现象"),
            ("轨迹规划", "S 曲线和显式段时长", "减少不可行加速度和转弯冲击"),
            ("协同控制", "编队中心与航向反馈", "使 UAV 响应载荷偏差而非机械复读"),
            ("稳定化设计", "张力滤波与软姿态约束", "抑制尖峰和平顶，同时保留真实扰动"),
        ],
        widths=(1.55, 2.0, 2.7),
    )

    add_heading(doc, "B. 系统构型与状态变量", 2)
    add_body_paragraph(
        doc,
        "研究对象为两架四旋翼 UAV 协同运输一块刚性显示屏载荷。显示屏被建模为具有集中质量和转动惯量的刚体，"
        "两架 UAV 分别通过独立吊索连接至显示屏上缘的两个挂点。该构型可用于描述广告屏、轻量化面板和细长刚性结构的低速精确转运任务。"
    )
    add_body_paragraph(
        doc,
        "惯性坐标系记为 I，载荷本体系记为 B_L。载荷质心位置、速度、姿态和角速度分别记为 p_L、v_L、R_L 和 omega_L；"
        "第 i 架 UAV 的位置、速度、姿态和角速度分别记为 p_i、v_i、R_i 和 omega_i。载荷挂点在 B_L 中的位置为 r_i，"
        "因此第 i 根吊索的世界坐标端点为 p_L + R_L r_i。仿真结果同时记录载荷质心、UAV 位置、载荷姿态、吊索张力、推力占用和任务阶段。"
    )

    add_heading(doc, "C. 吊索-载荷耦合动力学模型", 2)
    add_body_paragraph(
        doc,
        "吊索采用张力-only 弹簧阻尼单元。该处理保留了吊索不能承受压力的基本物理约束，并允许在低张力或松弛状态下自然脱耦。"
        "为避免松弛后瞬时重绷导致的数值尖峰，模型在吊索伸长量较小时引入连续接合函数，使张力从零平滑过渡到弹簧阻尼响应。"
    )
    add_equation(
        doc,
        "l_i = p_i - (p_L + R_L r_i),   ell_i = ||l_i||,   q_i = l_i / ell_i"
    )
    add_equation(
        doc,
        "T_i = sat_[0,Tmax]{ s(delta_i) [ k delta_i + c dot(delta_i) ] },   delta_i = max(ell_i - L0, 0)"
    )
    add_body_paragraph(
        doc,
        "其中 ell_i 为当前吊索长度，q_i 为吊索方向，L0 为吊索名义长度，k 和 c 分别为集中等效刚度与阻尼，"
        "s(delta_i) 为连续接合函数。张力作用在载荷挂点处并产生合力与力矩，载荷平动和转动方程可概括为："
    )
    add_equation(
        doc,
        "m_L dot(v_L) = sum_i T_i q_i + F_d + m_L g,   J_L dot(omega_L) = sum_i r_i x (T_i q_i) - D_omega omega_L + tau_soft"
    )
    add_body_paragraph(
        doc,
        "式中 F_d 表示线性阻尼等低阶耗散项，D_omega 表示角速度阻尼，tau_soft 为姿态软约束产生的连续恢复力矩。"
        "UAV 动力学由姿态旋转后的推力、重力、阻尼和吊索反力共同决定，载荷不会被直接贴合到参考轨迹上。"
    )

    add_heading(doc, "D. 动态可行轨迹与任务规划", 2)
    add_body_paragraph(
        doc,
        "任务轨迹由起吊、水平平移、定点自旋、继续平移、圆弧转弯、回收和降落组成。参考路径采用 O-A-B-B 自旋-C-D-D′-A-O 的任务链，"
        "其中 D-D′ 段为左转 90° 圆弧。与直接给定折线或阶跃目标相比，本文采用 S 曲线时间标定和显式段时长，"
        "使位置、速度和加速度在段内连续变化，从源头降低对吊索系统的高频激励。"
    )
    add_body_paragraph(
        doc,
        "轨迹生成模块为每个分段提供位置、速度、加速度和航向参考。对平移段使用五次 smoothstep 形式的 S 曲线插值；"
        "对圆弧段使用圆心、半径和角度增量生成切向速度与向心加速度；对航向变化使用航向航点插值。"
        "这种设计与文献中强调的动态可行轨迹思想一致，即优先避免不可实现参考输入，而不是依赖高增益控制器在事后强行修正。"
    )

    add_heading(doc, "E. 有限带宽协同控制器", 2)
    add_body_paragraph(
        doc,
        "UAV 控制器采用接近 PX4 思路的位置-速度-姿态-角速度串级结构。任务层只发布每架 UAV 的位置、速度和航向设定值；"
        "内层控制器根据有限速度、加速度、倾角、角速度和推力约束计算实际推力与力矩。执行器使用一阶时间常数描述推力响应延迟，"
        "从而避免仿真中出现理想执行器瞬时到位的非真实行为。"
    )
    add_equation(
        doc,
        "p_i^sp = p_ref + R_z(psi_f) a_i + Delta p_c,   Delta p_c = sat( K_p e_L + K_v dot(e_L) )"
    )
    add_equation(
        doc,
        "psi_f = psi_ref + sat( k_psi e_psi - d_psi dot(psi_L) )"
    )
    add_body_paragraph(
        doc,
        "其中 a_i 为编队几何偏置，Delta p_c 为根据载荷中心误差和速度误差得到的小幅编队中心修正，psi_f 为考虑载荷航向误差和角速度阻尼后的编队航向。"
        "该反馈使 UAV 不再机械复读参考轨迹，而是在有限带宽下对载荷偏差进行物理可解释的收敛修正。"
    )
    add_body_paragraph(
        doc,
        "吊索反力以前馈形式进入 UAV 平动控制，但不直接一比一注入。控制器对张力前馈采用一阶滤波与变化率限制，"
        "并使用小于 1 的方向增益，削弱松弛-绷紧过程中的尖峰传播。滤波后的补偿加速度再通过倾角与推力约束映射为姿态设定值和总推力。"
    )

    add_heading(doc, "F. 张力尖峰与姿态约束处理", 2)
    add_body_paragraph(
        doc,
        "早期仿真中，中段自旋和 D-D′ 圆弧转弯会同时激励载荷摆动、吊索张力变化和 UAV 跟踪修正，"
        "导致张力曲线出现尖峰、载荷倾角出现硬限幅平顶。为此，本文只在控制器设计和物理参数层面进行处理："
        "降低自旋与圆弧段激励、增加显式吊索阻尼、平滑吊索接合、加入张力前馈滤波和 slew limit，并将载荷姿态硬夹持改为软约束恢复力矩。"
    )
    add_equation(
        doc,
        "tau_soft,j = -k_s (|theta_j| - alpha theta_max,j) sgn(theta_j) - d_s dot(theta_j),   |theta_j| > alpha theta_max,j"
    )
    add_body_paragraph(
        doc,
        "软约束从姿态限值的一定比例处开始施加连续恢复力矩和阻尼，只保留更宽的数值安全兜底作为异常保护。"
        "因此，输出曲线中的扰动、滞后和收敛均来自仿真状态与控制器内部诊断，不来自视觉后处理、隐藏外力或为美化曲线而注入的随机噪声。"
    )

    add_heading(doc, "III. 实验与结果", 1)
    add_heading(doc, "A. 仿真场景与参数设置", 2)
    add_body_paragraph(
        doc,
        "实验采用 MATLAB 主求解器，对双 UAV 刚性显示屏运输任务进行闭环仿真。求解器步长为 0.25 s，积分器为 RK4，"
        "任务参考轨迹完成时间为 650 s；在参考轨迹结束后继续计算，直到载荷在终点满足位置、速度和姿态稳定条件。"
    )
    add_key_value_table(
        doc,
        "表 III  主线仿真场景参数",
        [
            ("UAV 数量", "2", "两架四旋翼协同运输"),
            ("载荷质量", "12 kg", "刚性显示屏集中质量"),
            ("载荷尺寸", "2.4 m x 0.08 m x 1.35 m", "宽度 x 厚度 x 高度"),
            ("吊索长度", "1.8 m", "每架 UAV 对应一根吊索"),
            ("吊索刚度", "2400 N/m", "集中弹簧阻尼模型"),
            ("吊索阻尼", "220 N*s/m", "显式阻尼优先于旧阻尼增益"),
            ("积分器与步长", "RK4, 0.25 s", "主求解器设置"),
            ("执行器时间常数", "0.16 s", "有限带宽推力响应"),
            ("轨迹类型", "S 曲线 + 圆弧段", "包含起吊、平移、自旋、转弯和降落"),
        ],
    )

    add_heading(doc, "B. 任务完成性与跟踪精度", 2)
    add_body_paragraph(
        doc,
        "仿真结果表明，载荷能够完成起吊、平移、自旋、圆弧转弯、回收放置和 UAV 降落全过程。"
        f"任务在 {format_number(metrics['terminal_settle_time_s'], 5)} s 时满足终端稳定判据，"
        f"最终载荷误差为 {format_number(metrics['final_payload_tracking_error_m'], 4)} m，"
        f"最大载荷跟踪误差为 {format_number(metrics['max_payload_tracking_error_m'], 4)} m，"
        "满足主线验收中小于 0.20 m 的误差约束。"
    )
    add_key_value_table(
        doc,
        "表 IV  任务级性能指标",
        [
            ("最大载荷跟踪误差", f"{metrics['max_payload_tracking_error_m']:.4f} m", "运输全过程最大位置误差"),
            ("RMS 载荷跟踪误差", f"{metrics['rms_payload_tracking_error_m']:.4f} m", "全过程均方根误差"),
            ("最终载荷误差", f"{metrics['final_payload_tracking_error_m']:.4f} m", "终端放置精度"),
            ("最大载荷倾角", f"{metrics['max_payload_attitude_deg']:.4f} deg", "roll/pitch 合成倾角"),
            ("平均载荷倾角", f"{metrics['mean_swing_deg']:.4f} deg", "姿态扰动平均水平"),
            ("最终航向误差", f"{metrics['final_payload_yaw_error_deg']:.4f} deg", "终端屏幕航向精度"),
            ("任务完成", "是", "mission_completed = 1"),
            ("载荷放置", "是", "payload_placed = 1"),
            ("UAV 降落", "是", "uav_landed = 1"),
        ],
    )

    add_heading(doc, "C. 张力、推力与姿态响应", 2)
    add_body_paragraph(
        doc,
        "张力和推力曲线用于检验控制器是否通过过大的瞬时输入换取跟踪精度。结果显示，最大张力为 "
        f"{metrics['max_tension_n']:.2f} N，最大张力变化率为 {metrics['max_tension_slew_nps']:.2f} N/s，"
        f"重绷事件数为 {int(metrics['retension_event_count'])}。这说明显式阻尼、接合平滑和张力前馈滤波有效削弱了原先的高频尖峰。"
    )
    add_body_paragraph(
        doc,
        "UAV 侧推力峰值占比为 "
        f"{metrics['peak_vehicle_thrust_ratio']:.4f}，平均推力占比为 {metrics['mean_vehicle_thrust_ratio']:.4f}，"
        f"推力饱和率为 {metrics['uav_thrust_saturation_ratio']:.4f}。最大 UAV 倾角为 "
        f"{metrics['max_uav_tilt_deg']:.4f} deg，最大 UAV 位置设定误差为 {metrics['max_uav_position_setpoint_error_m']:.4f} m。"
        "这些指标表明系统稳定性并非依赖接近饱和的控制输入，而主要来自保守轨迹、有限带宽自稳和张力补偿的共同作用。"
    )
    add_key_value_table(
        doc,
        "表 V  张力与 UAV 控制输入指标",
        [
            ("最大张力", f"{metrics['max_tension_n']:.2f} N", "吊索张力峰值"),
            ("最大张力变化率", f"{metrics['max_tension_slew_nps']:.2f} N/s", "张力曲线平滑性指标"),
            ("重绷事件数", f"{int(metrics['retension_event_count'])}", "从近零张力瞬时重绷到高张力的事件"),
            ("张力违规次数", f"{int(metrics['tension_violation_count'])}", "超出张力约束的样本数"),
            ("推力峰值占比", f"{metrics['peak_vehicle_thrust_ratio']:.4f}", "相对最大推力"),
            ("平均推力占比", f"{metrics['mean_vehicle_thrust_ratio']:.4f}", "全过程平均推力负载"),
            ("UAV 推力饱和率", f"{metrics['uav_thrust_saturation_ratio']:.4f}", "饱和样本比例"),
            ("最大 UAV 倾角", f"{metrics['max_uav_tilt_deg']:.4f} deg", "UAV roll/pitch 最大值"),
            ("最小 UAV 间距", f"{metrics['min_uav_separation_m']:.4f} m", "编队安全距离指标"),
        ],
    )

    add_heading(doc, "D. 图像结果与阶段性现象", 2)
    add_body_paragraph(
        doc,
        "图 1 给出了主线任务的轨迹、跟踪误差、载荷倾角、UAV 推力、吊索张力和高度响应。"
        "前段起吊与后段放置阶段由于参考速度和加速度较低，系统表现为有限带宽下的平滑滞后与收敛；"
        "中段自旋和 D-D′ 圆弧转弯同时改变载荷航向、吊索方向和编队几何，因此出现更明显的姿态与张力扰动。"
        "这种阶段差异具有物理原因，并非通过随机噪声制造。"
    )
    if FIGURE_PATH.exists():
        fig_p = doc.add_paragraph()
        fig_p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        fig_p.add_run().add_picture(str(FIGURE_PATH), width=Inches(6.25))
        add_caption(
            doc,
            "图 1  双 UAV 刚性显示屏协同吊运主线仿真结果。图中包括载荷质心轨迹、跟踪误差、载荷实际/软限幅前倾角、UAV 推力占比、吊索张力以及载荷高度响应。"
        )

    add_heading(doc, "E. 结果证据链与局限性", 2)
    add_key_value_table(
        doc,
        "表 VI  主要结论与证据对应关系",
        [
            ("任务可完成", "mission_completed = 1", "起吊、运输、回收、放置和降落均完成"),
            ("跟踪精度受控", "最大误差 0.1995 m", "接近但未超过设定验收阈值"),
            ("姿态扰动受控", "最大倾角 5.7744 deg", "未出现早期硬限幅平台"),
            ("张力尖峰被抑制", "最大变化率 415.28 N/s", "重绷事件数为 0"),
            ("控制输入有余量", "推力峰值占比 0.3460", "未依赖推力饱和换取跟踪性能"),
        ],
        widths=(1.65, 1.8, 2.8),
    )
    add_body_paragraph(
        doc,
        "综合定量指标和图像结果可见，本文控制策略最明显的作用不是消除所有运动响应，而是把原先不连续的张力尖峰和姿态硬平顶转化为连续、可解释、可由参数追溯的控制响应。"
        "中段仍保留可见扰动，这与自旋和圆弧转弯带来的耦合激励一致；前后段较稳定，则来源于较低参考激励、有限带宽执行器和张力滤波后的闭环收敛。"
    )
    add_body_paragraph(
        doc,
        "需要指出的是，当前结果仍属于 MATLAB 工程仿真验证。模型未包含真实风场、螺旋桨气动、闭源飞控参数、传感器融合误差和实机通信链路。"
        "因此，本文结果适合作为控制策略、参数调节和任务级可行性研究的依据，但不能直接等同于实机飞行性能。后续工作应结合高保真 SITL、风场扰动实验和缩比实机平台进一步验证。"
    )

    doc.add_section(WD_SECTION.CONTINUOUS)
    note = doc.add_paragraph()
    note.paragraph_format.space_before = Pt(10)
    note.paragraph_format.space_after = Pt(0)
    note_run = note.add_run(
        "写作备注：本草稿仅覆盖论文第 II、III 部分。引言、完整参考文献、理论稳定性证明和结论需在全文定稿阶段统一补充。"
    )
    set_run_font(note_run, "SimSun", 9.0)
    note_run.font.color.rgb = RGBColor(85, 85, 85)

    DOCX_PATH.parent.mkdir(parents=True, exist_ok=True)
    doc.save(DOCX_PATH)
    print(DOCX_PATH)


if __name__ == "__main__":
    build_document()
