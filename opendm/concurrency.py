from vmem import virtual_memory
from concurrent.futures import ThreadPoolExecutor
from opendm import log

def get_max_memory(minimum = 5, use_at_most = 0.5):
    """
    :param minimum minimum value to return (return value will never be lower than this)
    :param use_at_most use at most this fraction of the available memory. 0.5 = use at most 50% of available memory
    :return percentage value of memory to use (75 = 75%).
    """
    return max(minimum, (100 - virtual_memory().percent) * use_at_most)

def get_max_memory_mb(minimum = 100, use_at_most = 0.5):
    """
    :param minimum minimum value to return (return value will never be lower than this)
    :param use_at_most use at most this fraction of the available memory. 0.5 = use at most 50% of available memory
    :return value of memory to use in megabytes.
    """
    return max(minimum, (virtual_memory().available / 1024 / 1024) * use_at_most)

def get_total_memory():
    return virtual_memory().total

def parallel_map(func, items, max_workers=1, single_thread_fallback=True):
    """Drain the workers on failure and only retry unfinished items."""
    if max_workers <= 1:
        for item in items:
            func(item)
        return

    # Record successes so a failure never forces duplicate writes. In the
    # previous queue implementation all workers could exit with work pending.
    with ThreadPoolExecutor(max_workers=max_workers) as pool:
        jobs = [(pool.submit(func, item), item) for item in items]

    failed = []
    for job, item in jobs:
        try:
            job.result()
        except Exception:
            if not single_thread_fallback:
                raise
            failed.append(item)
    if failed:
        log.ODM_WARNING("Retrying %d failed tasks with one thread" % len(failed))
        for item in failed:
            func(item)
