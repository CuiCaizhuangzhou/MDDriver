"""Read-only simulation of the same register groups and E350 edges used by the workbench."""

from .job_progress import PROGRAMS, JobProgress


def demo_frames(program: int) -> list[dict]:
    spec = PROGRAMS[program]
    job = JobProgress(program, None, None, lambda: None)
    frames = []
    elapsed = 0

    def emit(raw: tuple[int, ...], seconds: int, *, stopped: bool = False) -> None:
        nonlocal elapsed
        elapsed += seconds
        reading = spec.decode(raw)
        assert reading is not None
        job.observe(reading, stopped=stopped)
        frames.append({**job.view, "elapsed": elapsed})

    if spec.assembly:
        emit((0, 0, 0), 0)
        emit((1, 0, 0), 5)
        emit((2, 0, 0), 1)

    def signal(screw: int, action: int) -> tuple[int, ...]:
        return (3, screw, action) if spec.assembly else (screw, action + 1)

    for screw in range(spec.count):
        emit(signal(screw, 0), 4 if spec.assembly and not screw else 1 if elapsed else 0)
        emit(signal(screw, 1), 3)
        for passed in (False, True) if screw == spec.count - 2 else (True,):
            emit(signal(screw, 2), 4)
            result = {
                "torque": (1.205, 1.212, 1.208, 1.218, 1.204, 1.211)[screw] if passed else 0.980,
                "angle": 167 + screw * 3 if passed else 132,
                "target_torque": 1.2,
                "result": "正常" if passed else "扭矩不足",
                "ok": passed,
            }
            job.record(job.current, result, passed)
            emit(signal(screw, 3), 3)
    emit(signal(spec.count - 1, 3), 2, stopped=True)
    return frames
