"""
机器人版本号类

机器人版本号格式为：
- MMMM 表示次版本号, 范围为0-9999
- N 表示修订号, 范围为0-9
- PPP 表示主版本号, 范围为0-9999
- BIGNUMBER: PPPPMMMMN
- STRING: PPPPMMMMN  Patch 为 0 时，不显示 Patch 部分, 比如 M(4), N(5),P(0) 表示为 45 而非 000000045 (0000,0004,5)
"""

# 同步维护: SDK 内嵌副本 src/kuavo_humanoid_sdk/kuavo_humanoid_sdk/common/robot_version.py 需同步更新
import warnings


class RobotVersion:
    """机器人版本号类，用于表示机器人版本号"""

    def __init__(self, major: int = 0, minor: int = 0, patch: int = 0):
        """
        从版本号数字创建 RobotVersion 对象

        Args:
            major: 主版本号 (0-9999)
            minor: 次版本号 (0-9)
            patch: 补丁版本号 (0-9999), 默认为0

        Raises:
            ValueError: 如果版本号超出有效范围
        """
        if major < 0 or major > 9999 or minor < 0 or minor > 9 or patch < 0 or patch > 9999:
            raise ValueError(
                f"RobotVersion: Invalid version numbers: {major}.{minor}.{patch} (must be non-negative and within valid ranges)"
            )
        self._major = major
        self._minor = minor
        self._patch = patch

    @staticmethod
    def _extract_major_minor_patch(big_number: int):
        """
        从大整数中提取 major, minor, patch

        Args:
            big_number: 大整数 (PPPPMMMMN 格式)

        Returns:
            tuple: (major, minor, patch)
        """
        minor = big_number % 10
        big_number //= 10
        major = big_number % 10000
        patch = big_number // 10000
        return major, minor, patch

    @staticmethod
    def create(big_number: int) -> "RobotVersion":
        """
        从大整数创建 RobotVersion 对象

        Args:
            big_number: 大整数

        Returns:
            RobotVersion 实例

        Raises:
            ValueError: 如果版本号超出有效范围
        """
        if not RobotVersion.is_valid(big_number):
            raise ValueError(
                f"RobotVersion.create: Invalid version number: {big_number} (extracted values out of valid range)"
            )
        major, minor, patch = RobotVersion._extract_major_minor_patch(big_number)
        return RobotVersion(major, minor, patch)

    @staticmethod
    def is_valid(big_number: int) -> bool:
        """
        判断版本号是否合法

        Args:
            big_number: 版本号数字 (应为 int，非 int 时会 warn 并尝试转为 int)

        Returns:
            是否合法（无法转为 int 或超出范围时返回 False）
        """
        if not isinstance(big_number, int):
            warnings.warn(
                f"RobotVersion.is_valid: big_number should be int, got {type(big_number).__name__}, converting to int",
                stacklevel=2,
            )
            try:
                big_number = int(big_number)
            except (TypeError, ValueError):
                return False
        if big_number < 0:
            return False
        major, minor, patch = RobotVersion._extract_major_minor_patch(big_number)
        if major < 0 or major > 9999 or minor < 0 or minor > 9 or patch < 0 or patch > 9999:
            return False
        return True

    def to_string(self) -> str:
        """
        将版本号转换为字符串

        Returns:
            版本号字符串 如 45, 100045, 4000045, 100000049
        """
        return str(self.version_number())

    def start_with(self, major: int, minor: int = None) -> bool:
        """
        判断版本号是否属于某个版本系列

        Args:
            major: 主版本号
            minor: 次版本号（可选）

        Returns:
            是否以 major（或 major.minor）开头

        Note:
            例如：45, 100045, 4000045, 100000049 都是属于 4 代系列
            例如：45, 100045, 4000045 都是属于 45 版本系列
        """
        if minor is None:
            return self._major == major
        else:
            return self._major == major and self._minor == minor

    def version_number(self) -> int:
        """
        获取版本号对应的 PPPPMMMMN 数字

        Returns:
            PPPPMMMMN 数字

        Note:
            例如：45 --> 45
            100045 --> 00045.1 --> 45.1 --> 4.5.1
            2000105 --> 00105.20 --> 105.20 --> 10.5.20
        """
        return self._minor + self._major * 10 + self._patch * 100000

    def version_name(self) -> str:
        """
        获取版本号标准的 semantic version 字符串

        Returns:
            版本号字符串 如 4.5.0, 10.5.20

        Note:
            例如：45 --> 4.5.0
            100045 --> 4.5.1
            2000105 --> 10.5.20
        """
        return f"{self._major}.{self._minor}.{self._patch}"

    def major(self) -> int:
        """获取主版本号"""
        return self._major

    def minor(self) -> int:
        """获取次版本号"""
        return self._minor

    def patch(self) -> int:
        """获取补丁版本号"""
        return self._patch

    def __eq__(self, other: "RobotVersion") -> bool:
        """判断两个版本号是否相等"""
        if not isinstance(other, RobotVersion):
            return NotImplemented
        return (
            self._major == other._major
            and self._minor == other._minor
            and self._patch == other._patch
        )

    def __ne__(self, other: "RobotVersion") -> bool:
        """判断两个版本号是否不相等"""
        return not self == other

    def __lt__(self, other: "RobotVersion") -> bool:
        """判断版本号是否小于另一个版本号"""
        if not isinstance(other, RobotVersion):
            return NotImplemented
        return (
            self._major < other._major
            or (self._major == other._major and self._minor < other._minor)
            or (
                self._major == other._major
                and self._minor == other._minor
                and self._patch < other._patch
            )
        )

    def __le__(self, other: "RobotVersion") -> bool:
        """判断版本号是否小于等于另一个版本号"""
        return self < other or self == other

    def __gt__(self, other: "RobotVersion") -> bool:
        """判断版本号是否大于另一个版本号"""
        return not (self <= other)

    def __ge__(self, other: "RobotVersion") -> bool:
        """判断版本号是否大于等于另一个版本号"""
        return not (self < other)

    def __str__(self) -> str:
        """返回版本号的字符串表示"""
        return f"RobotVersion({self.to_string()})"

    def __repr__(self) -> str:
        """返回版本号的详细字符串表示"""
        return f"RobotVersion(major={self._major}, minor={self._minor}, patch={self._patch})"


def _coerce_robot_version(version):
    """将 int/字符串/RobotVersion 转换为 RobotVersion，非法值返回 None。"""
    if isinstance(version, RobotVersion):
        return version
    try:
        version_number = int(version)
    except (TypeError, ValueError):
        return None
    if not RobotVersion.is_valid(version_number):
        return None
    return RobotVersion.create(version_number)


# 410062/410063 的 PPPPMMMMN 把 patch=4 进位后 major 变成 1006，
# start_with(major=6) 为假，但它们仍是 kuavo5w（黑漫 SG100 V4 轮臂）。
# 与 MobileManipulatorJoyCommandNode.cpp 的 is_wheel_ 保持一致。
WHEEL_ARM_VERSIONS_BEYOND_MAJOR = (410062, 410063)


def is_wheel_arm_version(version) -> bool:
    """major==6 的轮臂，以及编码后 major 不再是 6 的轮臂版本。"""
    robot_version = _coerce_robot_version(version)
    if robot_version is None:
        return False
    if robot_version.start_with(major=6):
        return True
    return robot_version.version_number() in WHEEL_ARM_VERSIONS_BEYOND_MAJOR


def is_tact_robot_type_compatible(tact_robot_type, current_robot_version) -> bool:
    """判断 .tact 文件 robotType 是否兼容当前机器人版本。"""
    tact_version = _coerce_robot_version(tact_robot_type)
    robot_version = _coerce_robot_version(current_robot_version)
    if tact_version is None or robot_version is None:
        return False

    # SG100 V4 IDs retain the wheel-arm action layout of 62/63.
    wheel_v4 = (410062, 410063)
    tact_major = 6 if tact_version.version_number() in wheel_v4 else tact_version.major()
    tact_minor = tact_version.minor()
    robot_major = 6 if robot_version.version_number() in wheel_v4 else robot_version.major()
    robot_minor = robot_version.minor()

    # 4.1/4.2 结构差异较大，只允许同小版本动作互通。
    if tact_major == 4 and tact_minor == 1:
        return robot_major == 4 and robot_minor == 1
    if tact_major == 4 and tact_minor == 2:
        return robot_major == 4 and robot_minor == 2

    # 4.3 及以上的 4 代动作互通，但不兼容 4.1/4.2。
    if tact_major == 4:
        return robot_major == 4 and robot_minor >= 3

    # 五代、六代、roban 一代动作按主版本互通，避免新增小版本反复补白名单。
    if tact_major == 5 and tact_minor == 2:
        return robot_major == 5
    if tact_major == 6 and tact_minor == 2:
        return robot_major == 6
    if tact_major == 1 :
        return robot_major == 1

    return tact_major == robot_major


# ============================================================================
# 版本注册表 —— 全项目 Python 端唯一源头
# 新增版本只需在此处加一行，其余逻辑（setup 脚本、工具链）自动生效。
# 格式: "显示版本": {"internal": 内部版本号, "series": 资源系列, "desc": 描述}
#   - 显示版本: 用户输入/展示用的版本号
#   - internal: 写入 ROBOT_VERSION 的数值
#   - series: 用于选择资源目录和机型判断 (kuavo4/kuavo5/kuavo5w/roban)
#   - desc: 版本说明
#
# Shell 端对应注册表: src/kuavo_common/scripts/robot_version.sh (保持同步)
# ============================================================================
VERSION_REGISTRY = {
    "42":   {"internal": 42,     "series": "kuavo4",  "desc": "短臂版本"},
    "45":   {"internal": 45,     "series": "kuavo4",  "desc": "长臂版本"},
    "49":   {"internal": 49,     "series": "kuavo4",  "desc": "pro max版本"},
    "45.1": {"internal": 100045, "series": "kuavo4",  "desc": "假手版"},
    "49.1": {"internal": 100049, "series": "kuavo4",  "desc": "展厅版"},
    "52":   {"internal": 52,     "series": "kuavo5",  "desc": "普通kuavo5"},
    "53":   {"internal": 53,     "series": "kuavo5",  "desc": "手臂pitch电机改ruiwo"},
    "53.2": {"internal": 200053, "series": "kuavo5",  "desc": "53 二指夹爪双足版"},
    "53.3": {"internal": 300053, "series": "kuavo5",  "desc": "53 强脑手双足版"},
    "53.4": {"internal": 400053, "series": "kuavo5",  "desc": "53 黑漫(heiman)灵巧手双足版"},
    "53.5": {"internal": 500053, "series": "kuavo5",  "desc": "53 O6灵巧手双足版"},
    "55":   {"internal": 55,     "series": "kuavo5",  "desc": "手臂部分电机改ruiwoPA4310"},
    "57":   {"internal": 57,     "series": "kuavo5",  "desc": "55基础上2/8/13关节使用单圈编码器"},
    "58":   {"internal": 58,     "series": "kuavo5",  "desc": "55基础上2/8/13关节使用弓望编码器，采用Youda驱动器"},
    "55.2": {"internal": 200055, "series": "kuavo5",  "desc": "55 二指夹爪双足版"},
    "55.3": {"internal": 300055, "series": "kuavo5",  "desc": "55 强脑手双足版"},
    "55.5": {"internal": 500055, "series": "kuavo5",  "desc": "55 O6灵巧手双足版"},
    "60":   {"internal": 60,     "series": "kuavo5w", "desc": "悟时底盘轮臂"},
    "61":   {"internal": 61,     "series": "kuavo5w", "desc": "玖物底盘轮臂"},
    "62":   {"internal": 62,     "series": "kuavo5w", "desc": "62夹爪轮臂"},
    "63":   {"internal": 63,     "series": "kuavo5w", "desc": "63轮臂版本"},
    "62.2": {"internal": 200062, "series": "kuavo5w", "desc": "62夹爪轮臂(v2)"},
    "62.3": {"internal": 300062, "series": "kuavo5w", "desc": "62夹爪轮臂(v3)"},
    "55.4":  {"internal": 400055, "series": "kuavo5",  "desc": "55 黑漫(heiman)灵巧手双足版"},
    "62.4":  {"internal": 400062, "series": "kuavo5w", "desc": "62 黑漫(heiman)灵巧手轮臂"},
    "63.2": {"internal": 200063, "series": "kuavo5w", "desc": "63夹爪轮臂(v2)"},
    "63.3":  {"internal": 300063, "series": "kuavo5w", "desc": "63 强脑手轮臂(v3)"},
    "63.4":  {"internal": 400063, "series": "kuavo5w", "desc": "63 黑漫(heiman)灵巧手轮臂"},
    "410062": {"internal": 410062, "series": "kuavo5w", "desc": "62 黑漫 SG100 V4 轮臂"},
    "410063": {"internal": 410063, "series": "kuavo5w", "desc": "63 黑漫 SG100 V4 轮臂"},
    "62.5":  {"internal": 500062, "series": "kuavo5w", "desc": "62 O6灵巧手轮臂"},
    "62.6":  {"internal": 600062, "series": "kuavo5w", "desc": "62 工业二指夹爪轮臂"},
    "62.7":  {"internal": 210062, "series": "kuavo5w", "desc": "62 二指夹爪轮臂(210062)"},
    "62.8":  {"internal": 310062, "series": "kuavo5w", "desc": "62 强脑手轮臂(310062)"},
    "63.5":  {"internal": 500063, "series": "kuavo5w", "desc": "63 O6灵巧手轮臂"},
    "13":   {"internal": 13,     "series": "roban",   "desc": "roban2.0版本"},
    "14":   {"internal": 14,     "series": "roban",   "desc": "roban2.1版本"},
    "15":   {"internal": 15,     "series": "roban",   "desc": "roban2.2版本"},
}


def get_valid_display_versions():
    """获取所有合法的显示版本号列表"""
    return list(VERSION_REGISTRY.keys())


def is_valid_version(version_str):
    """校验版本号是否合法"""
    return str(version_str) in VERSION_REGISTRY


def get_version_internal(version_str):
    """获取版本对应的内部版本号 (处理 45.1 -> 100045 等转换)"""
    info = VERSION_REGISTRY.get(str(version_str))
    return info["internal"] if info else version_str


def get_version_series(version_str):
    """获取版本所属的资源系列 (kuavo4/kuavo5/kuavo5w/roban)"""
    info = VERSION_REGISTRY.get(str(version_str))
    return info["series"] if info else "kuavo4"
