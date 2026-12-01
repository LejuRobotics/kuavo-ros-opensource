"""One explicit registry; task modules are imported only when selected."""
import importlib

TASKS = {
    1: ("开关件对齐", "robot_competition.tasks.task1"),
    2: ("食品盒收纳", "robot_competition.tasks.task2"),
    3: ("快递袋分拣", "robot_competition.tasks.task3"),
}


def load_task(task_id):
    title, module = TASKS[task_id]
    if module is None:
        raise ValueError("任务 {}（{}）尚未实现；请先接入该任务的仿真环境".format(task_id, title))
    task = importlib.import_module(module)
    for name in ("preflight", "prepare"):
        if not callable(getattr(task, name, None)):
            raise ValueError("任务缺少接口: " + name)
    return task
