"""rclpy 다중 스레드 실행기의 헛도는 대기를 줄인다."""

from concurrent.futures import ThreadPoolExecutor, wait

from rclpy.executors import MultiThreadedExecutor

# 짧은 콜백은 이 안에 끝난다. 긴 콜백은 기다리지 않고 다음 콜백을 받는다.
HANDOFF_WAIT_S = 0.002


class _HandoffPool(ThreadPoolExecutor):
    def submit(self, *args, **kwargs):
        future = super().submit(*args, **kwargs)
        wait((future,), timeout=HANDOFF_WAIT_S)
        return future


class HandoffExecutor(MultiThreadedExecutor):
    """
    콜백을 스레드에 넘긴 뒤 잠깐 GIL을 양보하는 MultiThreadedExecutor.

    기본 실행기는 넘긴 콜백이 GIL을 얻기 전에 다시 대기를 시작해 계속 깨어난다. 100 Hz /clock만
    받아도 코어 하나의 약 75%를 쓰고 메시지도 놓친다. 스레드 수와 콜백 그룹 규칙은 그대로다.
    """

    def __init__(self, num_threads, *, context=None):
        super().__init__(num_threads, context=context)
        # 기본 풀은 submit 전이라 아직 스레드를 만들지 않았다.
        self._executor = _HandoffPool(num_threads)
