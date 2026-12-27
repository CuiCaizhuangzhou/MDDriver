"""Coordinate program starts and AGV navigation on the same equipment."""

import logging
from collections.abc import Callable
from dataclasses import dataclass
from logging.handlers import RotatingFileHandler

from .agv import AgvRejected, AgvStatus
from .config import WriteItem, io_index_to_address
from .programs import Program
from .robot import RobotStatus, StartRejected

IDLE_PROGRAM = 1
ASSEMBLY_IDLE_PROGRAM = 18
ACTIVE_NAVIGATION = {1, 2, 3}
TERMINAL_NAVIGATION = {4, 5, 6}


LOG = logging.getLogger(__name__)
_handler = RotatingFileHandler("mddriver-agv.log", maxBytes=2_000_000, backupCount=3, encoding="utf-8", delay=True)
_handler.setFormatter(logging.Formatter("%(asctime)s %(message)s"))
LOG.addHandler(_handler)


class WorkflowUnknown(Exception):
    """A prerequisite command may have executed without confirmation."""


class ProgramStopped(StartRejected):
    """The operator terminated the robot program."""


@dataclass
class Navigation:
    source: str
    target: str
    connections: tuple[int, int]
    active_seen: bool = False
    cancelled: bool = False
    timed_out: bool = False


class Workflow:
    def __init__(self) -> None:
        self.program_run: tuple[tuple[int, int], int] | None = None
        self.navigation: Navigation | None = None
        self.needs_calibration = True
        self.calibration_connection: int | None = None
        self.vehicle_position: tuple[str, str, str] | None = None

    def observe_vehicle(self, vehicle: AgvStatus) -> None:
        station = vehicle.pose["current_station"]
        position = (vehicle.info["amr_id"], vehicle.info["current_map"], station)
        nav = vehicle.navigation
        moving = not vehicle.speed["is_stop"] or nav["task_status"] in ACTIVE_NAVIGATION
        if (
            moving
            or (self.vehicle_position is None and nav["task_status"] in TERMINAL_NAVIGATION)
            or (self.vehicle_position is not None and self.vehicle_position != position)
        ):
            self.needs_calibration = True
            self.invalidate_completion()
        self.vehicle_position = position

        trip = self.navigation
        if trip is not None and nav["target_id"] == trip.target:
            if nav["task_status"] in ACTIVE_NAVIGATION:
                trip.active_seen = True
            arrived = nav["task_status"] == 4 and station == trip.target != trip.source
            if not moving and nav["task_status"] in TERMINAL_NAVIGATION and (trip.active_seen or arrived):
                self.navigation = None

    def log_vehicle(self, event: str, vehicle: AgvStatus) -> None:
        trip = self.navigation
        LOG.warning(
            "AGV %s station=%s target=%s status=%s speed=%s emergency=%s location=%s pending=%s timed_out=%s",
            event,
            vehicle.pose["current_station"],
            vehicle.navigation["target_id"],
            vehicle.navigation["task_status"],
            vehicle.speed,
            vehicle.emergency["active"],
            vehicle.location_status,
            trip.target if trip else None,
            trip.timed_out if trip else None,
        )

    def require_vehicle_ready(self, vehicle: AgvStatus, *, recovering: bool = False) -> None:
        self.observe_vehicle(vehicle)
        if vehicle.emergency["active"]:
            self.log_vehicle("AGV 急停已激活", vehicle)
            raise AgvRejected("AGV 急停已激活")
        if (
            (self.navigation is not None and not (recovering and self.navigation.timed_out))
            or vehicle.navigation["task_status"] not in {0, *TERMINAL_NAVIGATION}
            or not vehicle.speed["is_stop"]
        ):
            self.log_vehicle("AGV 未确认停止，或仍有未结束的导航任务", vehicle)
            raise AgvRejected("AGV 未确认停止，或仍有未结束的导航任务")
        if vehicle.location_status not in {1, 3}:
            self.log_vehicle("AGV 定位未确认", vehicle)
            raise AgvRejected("AGV 定位未确认")

    def recheck_vehicle_stop(
        self, stage: str, vehicle: AgvStatus, read_next: Callable[[float], AgvStatus]
    ) -> AgvStatus:
        """Recheck a low stop flag. The caller waits and validates its own session between samples."""
        identity = (vehicle.info["amr_id"], vehicle.info["current_map"], vehicle.pose["current_station"])
        navigation = (vehicle.navigation["task_status"], vehicle.navigation["target_id"])
        stable = 0
        for attempt in range(5):
            self.log_vehicle(f"{stage} 停稳复核 {attempt}", vehicle)
            if (
                self.navigation is not None
                or navigation[0] not in {0, 4}
                or vehicle.emergency["active"]
                or vehicle.location_status not in {1, 3}
                or any(vehicle.speed[key] != 0 for key in ("vx", "vy", "w"))
            ):
                self.require_vehicle_ready(vehicle)
                raise AgvRejected("AGV 停稳复核期间速度非零")
            position = (vehicle.info["amr_id"], vehicle.info["current_map"], vehicle.pose["current_station"])
            if position != identity or navigation != (
                vehicle.navigation["task_status"],
                vehicle.navigation["target_id"],
            ):
                raise AgvRejected("AGV 停稳复核期间位置或导航状态变化")
            stable = stable + 1 if vehicle.speed["is_stop"] else 0
            if stable == 2:
                self.log_vehicle(f"{stage} 连续两次停稳，复核通过", vehicle)
                return vehicle
            if attempt == 4:
                break
            try:
                vehicle = read_next(0.2)
            except Exception:
                self.log_vehicle(f"{stage} 复核读取失败，上次反馈", vehicle)
                raise
        self.log_vehicle(f"{stage} 停稳复核未通过", vehicle)
        raise AgvRejected("AGV 未连续两次确认停稳，请核对设备状态")

    def force_calibration(self) -> None:
        """Require the next program start to repeat the force-control calibration (BitIn12)."""
        self.needs_calibration = True
        self.calibration_connection = None

    def prepare_program(
        self,
        program: Program,
        int2: int | None,
        robot: RobotStatus,
        vehicle: AgvStatus,
        robot_connection: int,
        int3: int | None = None,
        *,
        assembly_idle: bool = False,
    ) -> tuple[WriteItem, ...]:
        self.require_vehicle_ready(vehicle)
        station = vehicle.pose["current_station"]
        if program.station is not None and station != program.station:
            raise StartRejected(f"此程序要求 AGV 在 {program.station}，当前位置为 {station or '未知'}")

        if self.calibration_connection is not None and not robot.running:
            if self.calibration_connection == robot_connection and self._stopped_safely(robot):
                self.needs_calibration = False
            self.calibration_connection = None

        # Plan 18 only parks the arm. Leave calibration pending for the next work program.
        bool12 = WriteItem("bool", io_index_to_address("bool", 12), self.needs_calibration and not assembly_idle)
        items = []
        if int2 is not None:
            items.append(WriteItem("int", io_index_to_address("int", 2), int2))
        if int3 is not None:
            items.append(WriteItem("int", io_index_to_address("int", 3), int3))
        return (*items, bool12)

    @staticmethod
    def require_robot_stopped(robot: RobotStatus) -> None:
        if not robot.safety_ok or not robot.remote or robot.fault:
            raise StartRejected("机械臂急停、远程模式或故障反馈不允许执行动作")
        if robot.running or robot.paused:
            raise StartRejected("上一个机械臂动作尚未完成")

    @staticmethod
    def _stopped_safely(robot: RobotStatus) -> bool:
        return robot.safety_ok and robot.remote and not (robot.running or robot.paused or robot.fault)

    def record_start(self, program_id: int, outcome: str, connection: tuple[int, int]) -> None:
        if outcome == "started":
            self.program_run = (connection, program_id)
            if self.needs_calibration and program_id != ASSEMBLY_IDLE_PROGRAM:
                self.calibration_connection = connection[0]
        else:
            self.program_run = None
            if outcome == "unknown":
                self.calibration_connection = None

    def program_for_resume(self, vehicle: AgvStatus, connections: tuple[int, int]) -> int:
        self.require_vehicle_ready(vehicle)
        if self.program_run is None or self.program_run[0] != connections:
            raise StartRejected("无法确认原程序及 AGV 位置，请核对现场后处理")
        return self.program_run[1]

    def prepare_navigation(
        self,
        robot: RobotStatus,
        vehicle: AgvStatus,
        connection: tuple[int, int],
        *,
        idle_program: int | None = IDLE_PROGRAM,
    ) -> str:
        self.require_vehicle_ready(vehicle)
        self.require_robot_stopped(robot)
        if idle_program is not None and self.program_run != (connection, idle_program):
            raise StartRejected(f"移动 AGV 前须先启动程序 {idle_program}（IDLE），并等待机械臂结束")
        return vehicle.pose["current_station"]

    def prepare_resume(self, robot: RobotStatus, vehicle: AgvStatus, connections: tuple[int, int]) -> None:
        self.observe_vehicle(vehicle)
        if (
            self.navigation is None
            or self.navigation.connections != connections
            or vehicle.navigation["task_status"] != 3
            or vehicle.navigation["target_id"] != self.navigation.target
            or vehicle.emergency["active"]
            or not self._stopped_safely(robot)
        ):
            raise AgvRejected("恢复导航需要当前 API 下发的暂停任务，以及机械臂 IDLE 状态")

    def record_navigation(
        self, source: str, target: str, connections: tuple[int, int], status: dict | None
    ) -> Navigation:
        self.invalidate_completion()
        self.needs_calibration = True
        trip = self.navigation = Navigation(source, target, connections)
        if status is not None:
            self.observe_vehicle(AgvStatus(**status))
        return trip

    def record_cancel(self) -> None:
        if self.navigation is not None:
            self.navigation.cancelled = True
            self.navigation = None

    def invalidate_completion(self) -> None:
        self.program_run = None
        self.calibration_connection = None

    def record_recovery(self) -> None:
        if self.navigation is not None and self.navigation.timed_out:
            self.navigation = None
        self.invalidate_completion()
        self.needs_calibration = True
