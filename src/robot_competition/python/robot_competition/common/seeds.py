"""One seed sequence for action, collection and evaluation."""
DEFAULT_SEED = 47
MAX_SEED = 2**32 - 1


def seed_value(value):
    number = int(value)
    if not 0 <= number <= MAX_SEED:
        raise ValueError("种子必须在 0～4294967295 范围内")
    return number


def seed_for_round(seeds, index):
    """Zero-based attempt index; repeated and unsorted seeds are intentional."""
    if index < 0:
        raise ValueError("轮次不能为负数")
    seeds = seeds or (DEFAULT_SEED,)
    value = seeds[index] if index < len(seeds) else seeds[-1] + index - len(seeds) + 1
    return seed_value(value)
