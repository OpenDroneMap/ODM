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

    # Only pass a retry flag back to the caller. Keeping an ignored return
    # value or an exception traceback on each Future can pin all the worker
    # image buffers, just when a serial retry needs that memory.
    def needs_retry(item):
        try:
            func(item)
        except Exception:
            if not single_thread_fallback:
                raise
            return True
        return False

    with ThreadPoolExecutor(max_workers=max_workers) as pool:
        jobs = [(pool.submit(needs_retry, item), item) for item in items]

    failed = [item for job, item in jobs if job.result()]
    if failed:
        log.ODM_WARNING("Retrying %d failed tasks with one thread" % len(failed))
        for item in failed:
            func(item)
