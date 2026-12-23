"""生成 docs/subsystems/diagrams/ 下的架构 SVG。运行：python3 scripts/generate_diagrams.py"""

from pathlib import Path

OUT = Path(__file__).resolve().parents[1] / "docs/subsystems/diagrams"
FONT = "'Noto Sans CJK SC','PingFang SC','Source Han Sans SC','Microsoft YaHei',sans-serif"
MONO = "'JetBrains Mono','SF Mono','DejaVu Sans Mono',ui-monospace,monospace"
INK, SLATE, LINE, PAPER, ACCENT, NAVY = (
    "#15191e",
    "#5b6570",
    "#cfcabf",
    "#ffffff",
    "#e8501f",
    "#1f3a5f",
)
STYLES = {  # fill, stroke, title colour, sub colour, dash
    "plain": (PAPER, INK, INK, SLATE, ""),
    "old": ("#e9e6df", "#9a968c", INK, SLATE, ""),
    "drop": ("none", "#9a968c", SLATE, SLATE, "6 5"),
    "new": ("#fff4ee", ACCENT, INK, SLATE, ""),
    "core": (ACCENT, ACCENT, "#ffffff", "#ffe3d6", ""),
    "hw": (NAVY, NAVY, "#ffffff", "#c6d3e3", ""),
}


def box(x, y, w, h, title, sub=(), kind="plain"):
    fill, stroke, colour, sub_colour, dash = STYLES[kind]
    out = [
        (
            f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="{fill}" '
            f'stroke="{stroke}" stroke-width="1.6" stroke-dasharray="{dash}"/>'
        )
    ]
    top = y + h / 2 - 9 * len(sub) + 6
    out.append(
        f'<text x="{x + w / 2}" y="{top}" text-anchor="middle" font-size="17" font-weight="700" '
        f'fill="{colour}">{title}</text>'
    )
    for i, line in enumerate(sub):
        out.append(
            f'<text x="{x + w / 2}" y="{top + 21 + 18 * i}" text-anchor="middle" font-size="12.5" '
            f'font-family="{MONO}" fill="{sub_colour}">{line}</text>'
        )
    return "".join(out)


def arrow(points, label=None, colour=INK, dashed=False, at=None):
    path = " ".join(f"{'M' if i == 0 else 'L'}{x} {y}" for i, (x, y) in enumerate(points))
    marker = "a" if colour == INK else "b" if colour == ACCENT else "c"
    out = (
        f'<path d="{path}" fill="none" stroke="{colour}" stroke-width="1.6" '
        f'stroke-dasharray="{"5 4" if dashed else ""}" marker-end="url(#{marker})"/>'
    )
    if label:
        x, y = at or ((points[0][0] + points[1][0]) / 2, (points[0][1] + points[1][1]) / 2 - 7)
        out += (
            f'<text x="{x}" y="{y}" text-anchor="middle" font-size="12" font-family="{MONO}" '
            f'fill="{SLATE}">{label}</text>'
        )
    return out


def tag(x, y, text, colour=SLATE):
    return (
        f'<text x="{x}" y="{y}" font-size="13" font-family="{MONO}" fill="{colour}">{text}</text>'
    )


def heading(x, y, text):
    return (
        f'<text x="{x}" y="{y}" font-size="12" letter-spacing="2" font-family="{MONO}" '
        f'fill="{SLATE}">{text}</text>'
    )


def svg(width, height, parts):
    markers = "".join(
        f'<marker id="{name}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" '
        f'orient="auto-start-reverse"><path d="M0 0L10 5L0 10z" fill="{colour}"/></marker>'
        for name, colour in (("a", INK), ("b", ACCENT), ("c", SLATE))
    )
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" '
        f'font-family="{FONT}"><defs>{markers}</defs>{"".join(parts)}</svg>\n'
    )


def legacy():
    """go2_play_infer 真机入口 onnx_controller_real_go2_mit.py 的数据流。"""
    p = [
        heading(30, 24, "输入"),
        heading(330, 24, "观测 · 推理"),
        heading(630, 24, "动作映射"),
        heading(940, 24, "输出"),
    ]
    p += [
        box(30, 40, 230, 90, "手柄", ["LowState.wireless_remote"], "drop"),
        box(30, 170, 230, 100, "Go2 LowState", ["DDS rt/lowstate", "q · dq · IMU"], "hw"),
        box(30, 310, 230, 110, "Airbot 臂", ["arm_sdk :50051", "每拍 7 次读"], "hw"),
        box(330, 150, 230, 110, "观测拼接", ["HIM 5 帧历史", "重力 = Rᵀ·(0,0,−1)"], "old"),
        box(330, 310, 230, 90, "ONNX", ["onnxruntime · CPU"], "old"),
        box(630, 40, 240, 90, "腿 = 默认 + 0.5·a", ["12 关节"], "old"),
        box(630, 190, 240, 110, "臂 = q + 0.2·a + Δq", ["DLS IK", "mmk2_kdl_py"], "drop"),
        box(630, 360, 240, 70, "夹爪开合", ["±5 N·m"], "old"),
        box(940, 40, 230, 90, "LowCmd", ["rt/lowcmd · CRC", "Kp 60 · Kd 2"], "hw"),
        box(940, 200, 230, 90, "move_joint", ["MIT Kp / Kd"], "hw"),
        box(940, 360, 230, 70, "move_eef", [], "hw"),
    ]
    p += [
        arrow([(260, 85), (295, 85), (295, 180), (330, 180)], "速度"),
        arrow([(260, 220), (330, 220)]),
        arrow([(260, 345), (295, 345), (295, 240), (330, 240)]),
        arrow([(445, 260), (445, 310)]),
        arrow([(560, 340), (595, 340), (595, 85), (630, 85)]),
        arrow([(560, 370), (610, 370), (610, 245), (630, 245)]),
        arrow([(870, 85), (940, 85)]),
        arrow([(870, 245), (940, 245)]),
        arrow([(870, 395), (940, 395)]),
        arrow(
            [(260, 58), (578, 58), (578, 215), (630, 215)],
            "末端目标",
            dashed=True,
            colour=SLATE,
            at=(420, 50),
        ),
    ]
    p += [
        f'<rect x="30" y="500" width="1140" height="44" rx="8" fill="none" stroke="{LINE}" stroke-width="1.6"/>',
        tag(50, 527, "while True: run(); time.sleep(0.01)", INK),
        tag(470, 527, "无截止期"),
        tag(590, 527, "无安全门"),
        tag(710, 527, "入口缺 onnx_controller_mit", ACCENT),
    ]
    return svg(1200, 560, p)


def architecture():
    """play_mimic_infer 拟议架构：命令层 → 控制核 → 臂伺服 / 后端。"""
    p = [
        box(30, 20, 230, 80, "终端键盘", ["W A S D", "I K · J L · U O"], "plain"),
        box(30, 115, 230, 70, "Web 控制台", ["HTTP · 键盘/按钮", "日志 · 电量 · 急停"], "new"),
        box(330, 30, 250, 150, "Teleop 命令层", ["限加速 · 限速", "回位再走"], "new"),
        box(660, 30, 250, 90, "Ground", ["G → armbase", "IMU 倾角 + 腿 FK 估高"], "new"),
        box(960, 30, 210, 90, "记录", ["commands.npz", "trace.npz"], "plain"),
        box(30, 200, 230, 130, "StateSnapshot", ["q · dq · gyro · up", "时戳"], "plain"),
        f'<rect x="330" y="200" width="580" height="130" rx="8" fill="#fff4ee" stroke="{ACCENT}" stroke-width="1.6"/>',
        heading(350, 224, "CONTROLLER · 纯函数"),
        box(350, 240, 150, 70, "obs 76", [], "plain"),
        box(545, 240, 150, 70, "ONNX", ["C2-bow 00250"], "core"),
        box(740, 240, 150, 70, "act 18", ["关节目标"], "plain"),
        box(960, 200, 210, 130, "安全门", ["超龄 · 倾角 · 断键", "→ 阻尼"], "new"),
        box(
            30,
            430,
            470,
            120,
            "后端",
            ["真机 RobotIO · Go2 DDS · Airbot PVT", "仿真 SimIO · MuJoCo（PC）"],
            "hw",
        ),
        box(540, 430, 240, 120, "ArmServo", ["LPF 100 Hz · 200 Hz 线程", "PVT 速度 π"], "new"),
        box(820, 430, 350, 120, "50 Hz", ["截止期 · 故障锁存"], "plain"),
    ]
    p += [
        arrow([(260, 60), (330, 60)]),
        arrow([(260, 150), (330, 150)]),
        arrow([(580, 75), (660, 75)], "目标 G"),
        arrow([(455, 180), (455, 200)], "速度", at=(480, 165)),
        arrow([(785, 120), (785, 200)], "目标", at=(810, 165)),
        arrow([(260, 265), (330, 265)]),
        arrow([(500, 275), (545, 275)]),
        arrow([(695, 275), (740, 275)]),
        arrow([(910, 265), (960, 265)]),
        arrow([(400, 330), (400, 430)], "腿 12", colour=ACCENT, at=(430, 385)),
        arrow([(660, 330), (660, 430)], "臂 6", colour=ACCENT, at=(690, 385)),
        arrow([(540, 490), (500, 490)], "PVT"),
        arrow([(150, 430), (150, 330)], "状态", at=(175, 385)),
        arrow([(1000, 330), (1000, 395), (470, 395), (470, 430)], dashed=True, colour=SLATE),
        arrow([(910, 230), (935, 230), (935, 75), (960, 75)], dashed=True, colour=SLATE),
        arrow([(930, 430), (930, 412), (900, 412), (900, 330)], dashed=True, colour=SLATE),
    ]
    return svg(1200, 580, p)


def diagnosis():
    """sim2real 排障闭环：真机录制 / 单臂标定 → 仿真复现 → 部署修正与训练需求。"""
    p = [
        heading(30, 26, "真机"),
        box(30, 40, 200, 90, "run", ["Go2 + Airbot", "50 Hz 策略"], "hw"),
        box(290, 40, 220, 90, "MCAP 录制", ["100 Hz 关节 · 指令", "收包时刻"], "new"),
        box(30, 190, 200, 90, "arm_mit_calib", ["单臂 · 浏览器", "阶跃 · 扫频"], "hw"),
        box(290, 190, 220, 90, "arm_mit.yaml", ["Kp Kd 稳定区间", "延迟 · dq 噪声"], "new"),
        heading(580, 26, "PC 分析"),
        box(580, 40, 180, 60, "report", ["主频 · 峰峰 · 延迟"], "plain"),
        box(580, 115, 180, 60, "viser 回放", ["3D 姿态"], "plain"),
        box(580, 190, 180, 90, "MuJoCo 对比", ["实测目标回放", "跟踪差"], "plain"),
        box(830, 100, 160, 120, "仿真复现", ["加入实测", "延迟 · 噪声 · 增益"], "core"),
        box(1040, 40, 140, 90, "部署修正", ["观测滤波", "增益 · 延迟补偿"], "new"),
        box(1040, 190, 140, 90, "训练需求", ["PRD R4 · R7", "执行器模型"], "new"),
    ]
    p += [
        arrow([(230, 85), (290, 85)]),
        arrow([(230, 235), (290, 235)]),
        arrow([(510, 70), (580, 70)]),
        arrow([(510, 95), (545, 95), (545, 145), (580, 145)]),
        arrow([(510, 110), (530, 110), (530, 220), (580, 220)]),
        arrow([(510, 250), (580, 250)]),
        arrow([(760, 70), (795, 70), (795, 130), (830, 130)]),
        arrow([(760, 235), (795, 235), (795, 190), (830, 190)]),
        arrow([(990, 130), (1015, 130), (1015, 85), (1040, 85)], colour=ACCENT),
        arrow([(990, 190), (1015, 190), (1015, 235), (1040, 235)], colour=ACCENT),
        arrow(
            [(1110, 40), (1110, 10), (130, 10), (130, 40)],
            "复测",
            colour=SLATE,
            dashed=True,
            at=(400, 26),
        ),
    ]
    return svg(1200, 300, p)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    for name, build in (
        ("legacy-dataflow", legacy),
        ("architecture", architecture),
        ("diagnosis-loop", diagnosis),
    ):
        (OUT / f"{name}.svg").write_text(build(), encoding="utf-8")
        print(OUT / f"{name}.svg")
