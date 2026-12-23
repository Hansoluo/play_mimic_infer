"""Command-line entry: play_mimic_infer {check,run,stop,report,replay,version}."""

import argparse
import sys

from . import __version__


def main(argv=None):
    parser = argparse.ArgumentParser(prog="play_mimic_infer")
    parser.add_argument("--version", action="version", version=__version__)
    commands = parser.add_subparsers(dest="command", required=True)

    commands.add_parser("version", help="显示版本")

    check = commands.add_parser("check", help="只读自检：不使能电机，不发布 LowCmd")
    check.add_argument("--net", default="eth0", help="机器人内部网网卡，默认 eth0")
    check.add_argument("--policy")
    check.add_argument("--manifest")
    check.add_argument("--require-arm", action="store_true", help="臂不可用时判失败")

    run = commands.add_parser("run", help="真机运行：终端键盘控制")
    _add_run_args(run)

    web = commands.add_parser("web", help="真机运行：浏览器 web 控制台（真机 + MuJoCo 双视图）")
    _add_run_args(web)
    web.add_argument("--host", default="0.0.0.0", help="监听地址，默认 0.0.0.0（局域网可访问）")
    web.add_argument("--port", type=int, default=8080)
    web.add_argument("--viser-port", type=int, default=18082, help="真机 Viser 端口，仿真用 +1")

    report = commands.add_parser("report", help="分析录制目录：主频、峰峰、dq 噪声、延迟")
    report.add_argument("dir", help="~/play_mimic_infer_logs/<时间> 或 --record 指定的目录")

    replay = commands.add_parser("replay", help="网页回放录制目录（浏览器打开）")
    replay.add_argument("dir")
    replay.add_argument("--host", default="0.0.0.0", help="默认 0.0.0.0，局域网可访问")
    replay.add_argument("--port", type=int, default=8080)
    replay.add_argument(
        "--viewer",
        choices=("auto", "viser", "html"),
        default="auto",
        help="viser 用 URDF 网格回放（需 viser），html 为无依赖单页；auto 优先 viser",
    )

    stop = commands.add_parser("stop", help="停止正在运行的 run（SIGINT 阻尼停机）")
    stop.add_argument(
        "--timeout", type=float, default=10.0, help="等 run 退出的秒数，超时后再发 SIGTERM，默认 10"
    )

    args = parser.parse_args(argv)
    if args.command == "version":
        print(__version__)
        return 0
    if args.command == "report":
        from . import report as report_module

        return report_module.run(args)
    if args.command == "replay":
        return _replay(args)
    if args.command == "stop":
        from . import stop as stop_module

        return stop_module.run(args)
    if args.command == "check":
        from . import check

        return check.run(args)
    if args.command in ("run", "web"):
        if args.kp is None or args.kd is None:
            import yaml

            from . import paths

            motor = yaml.safe_load(paths.MOTOR.read_text())
            args.kp = args.kp if args.kp is not None else float(motor["kp"][0])
            args.kd = args.kd if args.kd is not None else float(motor["kd"][0])
        if args.command == "run":
            from . import run

            return run.run(args)
        from . import web

        return web.run(args)
    parser.error("unknown command")
    return 2


def _add_run_args(parser):
    parser.add_argument("--net", default="eth0")
    parser.add_argument("--can", default="can0")
    parser.add_argument(
        "--legs-only",
        "--no-arm",
        dest="legs_only",
        action="store_true",
        help="不连接机械臂（仅用于未装臂的台架测试；装了臂必须去掉此项）",
    )
    parser.add_argument("--kp", type=float, default=None)
    parser.add_argument("--kd", type=float, default=None)
    parser.add_argument("--duration", type=float, default=None, help="运行秒数后自动停止")
    parser.add_argument("--record", help="记录目录，默认 ~/play_mimic_infer_logs/<时间>")
    parser.add_argument(
        "--arm-mode",
        choices=("pvt", "mit"),
        default="pvt",
        help="臂控制模式：pvt 为驱动位置环（默认），mit 下发训练 Kp/Kd",
    )


def _replay(args):
    if args.viewer != "html":
        try:
            from . import viewer as viewer_module

            viewer_module.run(args)
            return 0
        except ImportError as exc:
            if args.viewer == "viser":
                raise SystemExit(
                    f"viser 不可用：{exc}；换 --viewer html 或 pip install viser yourdfpy"
                ) from exc
    from . import replay as replay_module

    return replay_module.run(args)


if __name__ == "__main__":
    sys.exit(main())
