import argparse
import sys

from .tasks.registry import TASKS
from .common.seeds import DEFAULT_SEED, seed_value, seed_for_round


def positive(value):
    try:
        number = int(value)
    except ValueError:
        raise argparse.ArgumentTypeError("数量必须是正整数")
    if number < 1:
        raise argparse.ArgumentTypeError("数量必须是正整数")
    return number


def parse_args(argv=None):
    parser = argparse.ArgumentParser(prog="./run_sim_competition.sh",
        description="比赛仿真框架：Docker 安装、构建、标准动作、采集及外部模型评测")
    commands = parser.add_subparsers(dest="command", required=True)
    setup = commands.add_parser("setup", help="创建或校验 Docker 容器")
    setup.add_argument("--mount-collect-path", help="宿主机 BAG 根目录")
    build = commands.add_parser("build", help="容器内编译")
    build.add_argument("-j", type=positive, default=8, metavar="N")
    task = commands.add_parser("task", help="选择任务，默认 eval")
    task.add_argument("task_id", type=int, choices=TASKS, nargs="?")
    mode = task.add_mutually_exclusive_group()
    mode.add_argument("--action", type=positive, nargs="?", const=1, metavar="N")
    mode.add_argument("--collect", type=positive, nargs="?", const=1, metavar="N")
    # A distinct const keeps bare --eval mutually exclusive with other modes.
    mode.add_argument("--eval", type=positive, nargs="?", const=0, metavar="N")
    task.add_argument("--seed", type=seed_value, nargs="+", default=[DEFAULT_SEED], metavar="S",
                      help="按顺序使用的种子；用完后从最后一个值递增，默认47")
    task.add_argument("--headless", action="store_true", help="不打开原生窗口，保留相机和录包")
    task.add_argument("--real", action="store_true", help="采集数量按本次成功保存的 BAG 计算")
    commands.add_parser("stop", help="停止本框架的运行会话")
    commands.add_parser("status", help="查看容器与会话状态")
    argv = sys.argv[1:] if argv is None else argv
    args = parser.parse_args(argv or ["--help"])
    if args.command == "task":
        if args.real and args.collect is None:
            parser.error("--real 只能与 --collect 配合")
        args.mode = "collect" if args.collect is not None else "action" if args.action else "eval"
        args.rounds = args.collect if args.mode == "collect" else args.action if args.mode == "action" else (args.eval or None)
        if args.rounds is not None and not args.real:
            try:
                seed_for_round(args.seed, args.rounds - 1)
            except ValueError as error:
                parser.error(str(error))
        if args.task_id is None:
            if not sys.stdin.isatty():
                parser.error("非交互终端请填写任务编号，例如 task 1 --eval")
            for task_id, (title, module) in TASKS.items():
                print("{}: {} [{}]".format(task_id, title, "可运行" if module else "尚未实现"))
            print("q: 退出")
            try:
                choice = input("选择任务（默认模式 eval）: ").strip()
            except EOFError:
                raise SystemExit(0)
            if choice.lower() == "q":
                raise SystemExit(0)
            if choice not in ("1", "2", "3"):
                parser.error("请选择任务 1、2、3 或 q")
            args.task_id = int(choice)
    return args
