#!/usr/bin/env python3
"""Sequential Nav2 patrol node built on the native rclpy ActionClient API."""

from __future__ import annotations

import math
import os
from typing import Any, Dict, List, Optional

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: "UNKNOWN",
    GoalStatus.STATUS_ACCEPTED: "ACCEPTED",
    GoalStatus.STATUS_EXECUTING: "EXECUTING",
    GoalStatus.STATUS_CANCELING: "CANCELING",
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_CANCELED: "CANCELED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
}


class PatrolNode(Node):
    """Send patrol goals one by one and only report arrival on SUCCEEDED."""

    def __init__(self) -> None:
        super().__init__("patrol_node")

        self.declare_parameter("frame_id", "map")
        self.declare_parameter("points_file", "")
        self.declare_parameter("goal_timeout_sec", 120.0)
        self.declare_parameter("max_retries", 1)
        self.declare_parameter("retry_interval_sec", 2.0)
        self.declare_parameter("on_failure", "skip")

        self._frame_id = str(self.get_parameter("frame_id").value).strip()
        if not self._frame_id:
            raise ValueError("参数 frame_id 不能为空")

        points_file = str(self.get_parameter("points_file").value).strip()
        if not points_file:
            # 包内自带默认点位，安装到 share/patrol_node/config 下。
            points_file = os.path.join(
                get_package_share_directory("patrol_node"),
                "config",
                "patrol_points.yaml",
            )
        points_file = os.path.expandvars(os.path.expanduser(points_file))
        self._points_file = os.path.abspath(points_file)

        self._goal_timeout_sec = float(
            self.get_parameter("goal_timeout_sec").value
        )
        self._max_retries = int(self.get_parameter("max_retries").value)
        self._retry_interval_sec = float(
            self.get_parameter("retry_interval_sec").value
        )
        self._on_failure = str(
            self.get_parameter("on_failure").value
        ).strip().lower()

        if self._goal_timeout_sec <= 0.0:
            raise ValueError("goal_timeout_sec 必须大于 0")
        if self._max_retries < 0:
            raise ValueError("max_retries 不能小于 0")
        if self._retry_interval_sec < 0.0:
            raise ValueError("retry_interval_sec 不能小于 0")
        if self._on_failure not in ("skip", "stop"):
            raise ValueError("on_failure 只能是 'skip' 或 'stop'")

        self._points = self._load_points(self._points_file)

        self._client: ActionClient = ActionClient(
            self, NavigateToPose, "navigate_to_pose"
        )

        # Patrol state. Only one navigation goal is active at a time.
        self._index = 0
        self._retries = 0
        self._point_active = False
        self._current_point: Optional[Dict[str, Any]] = None
        self._current_attempt = 0
        self._goal_handle = None
        self._cancel_reason: Optional[str] = None
        self._outcomes: List[Dict[str, Any]] = []
        self._finished = False

        # One-shot timers are cancelled by setting the handle to None.
        self._start_timer = None
        self._retry_timer = None
        self._timeout_timer = None
        self._server_wait_ticks = 0

        point_names = " -> ".join(point["name"] for point in self._points)
        self.get_logger().info(f"已加载 {len(self._points)} 个巡逻点：{point_names}")
        self.get_logger().info(
            "巡逻参数："
            f"frame_id={self._frame_id}, "
            f"goal_timeout_sec={self._goal_timeout_sec:.1f}, "
            f"max_retries={self._max_retries}, "
            f"retry_interval_sec={self._retry_interval_sec:.1f}, "
            f"on_failure={self._on_failure}"
        )
        self.get_logger().info(f"点位文件：{self._points_file}")

        # Use a timer instead of sleeping in the constructor/callback.
        self._start_timer = self.create_timer(0.5, self._wait_for_server)

    # ------------------------------------------------------------------
    # Configuration
    # ------------------------------------------------------------------
    def _load_points(self, path: str) -> List[Dict[str, Any]]:
        if not os.path.isfile(path):
            raise FileNotFoundError(
                f"点位文件不存在：{path}。"
                "请检查 points_file 参数，或先重新构建 patrol_node 包。"
            )

        try:
            with open(path, "r", encoding="utf-8") as stream:
                data = yaml.safe_load(stream)
        except yaml.YAMLError as exc:
            raise ValueError(f"点位 YAML 解析失败：{exc}") from exc

        if not isinstance(data, dict):
            raise ValueError("点位文件顶层必须是 YAML 字典")

        file_frame = data.get("frame_id")
        if file_frame is not None and str(file_frame) != self._frame_id:
            raise ValueError(
                f"点位文件 frame_id={file_frame!r} 与参数 frame_id="
                f"{self._frame_id!r} 不一致"
            )

        raw_points = data.get("points")
        if not isinstance(raw_points, list) or not raw_points:
            raise ValueError("点位文件必须包含非空的 points 列表")

        points: List[Dict[str, Any]] = []
        names = set()
        for index, raw in enumerate(raw_points, start=1):
            if not isinstance(raw, dict):
                raise ValueError(f"第 {index} 个点位不是 YAML 字典")

            name = str(raw.get("name", "")).strip()
            if not name:
                raise ValueError(f"第 {index} 个点位缺少 name")
            if name in names:
                raise ValueError(f"点位名称重复：{name}")
            names.add(name)

            if "x" not in raw or "y" not in raw:
                raise ValueError(f"点位 {name} 缺少 x 或 y")

            try:
                x = float(raw["x"])
                y = float(raw["y"])
                yaw = float(raw.get("yaw", 0.0))
            except (TypeError, ValueError) as exc:
                raise ValueError(
                    f"点位 {name} 的 x/y/yaw 必须是数字"
                ) from exc

            if not all(math.isfinite(value) for value in (x, y, yaw)):
                raise ValueError(f"点位 {name} 的坐标包含 NaN 或无穷大")

            points.append({"name": name, "x": x, "y": y, "yaw": yaw})

        return points

    # ------------------------------------------------------------------
    # Goal lifecycle
    # ------------------------------------------------------------------
    def _wait_for_server(self) -> None:
        if self._finished:
            self._clear_start_timer()
            return

        if not self._client.server_is_ready():
            self._server_wait_ticks += 1
            if self._server_wait_ticks == 1 or self._server_wait_ticks % 10 == 0:
                self.get_logger().info(
                    "等待 navigate_to_pose Action Server 就绪……"
                )
            return

        self._clear_start_timer()
        self.get_logger().info("navigate_to_pose 已就绪，开始巡逻")
        self._send_current()

    def _send_current(self) -> None:
        if self._finished:
            return

        if self._index >= len(self._points):
            self._finish()
            return

        point = self._points[self._index]
        self._current_point = point
        self._current_attempt = self._retries + 1
        self._point_active = True
        self._goal_handle = None
        self._cancel_reason = None

        goal = NavigateToPose.Goal()
        goal.pose = self._make_pose(point)

        self.get_logger().info(
            f"[{point['name']}] 第 {self._current_attempt} 次发送目标 "
            f"({point['x']:.2f}, {point['y']:.2f}, yaw={point['yaw']:.2f})，"
            "等待导航结果"
        )

        try:
            send_future = self._client.send_goal_async(
                goal, feedback_callback=self._on_feedback
            )
        except Exception as exc:  # noqa: BLE001 - report the failure and continue
            self._point_active = False
            self.get_logger().error(f"[{point['name']}] 发送目标异常：{exc}")
            self._handle_attempt_failure(f"发送目标异常：{exc}")
            return

        send_future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future) -> None:
        if self._finished or not self._point_active:
            return

        point = self._current_point
        assert point is not None
        name = point["name"]

        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001 - treat transport errors as failure
            self._point_active = False
            self.get_logger().error(f"[{name}] 获取目标响应异常：{exc}")
            self._handle_attempt_failure(f"目标响应异常：{exc}")
            return

        if not goal_handle.accepted:
            self._point_active = False
            self.get_logger().warning(
                f"[{name}] 第 {self._current_attempt} 次目标：失败（被 Nav2 拒绝）"
            )
            self._handle_attempt_failure("目标被拒绝")
            return

        self._goal_handle = goal_handle
        self.get_logger().info(f"[{name}] 目标已被接受，开始执行")
        self._arm_timeout()

        try:
            result_future = goal_handle.get_result_async()
        except Exception as exc:  # noqa: BLE001 - a result transport error is a failure
            self._clear_timeout_timer()
            self._point_active = False
            self.get_logger().error(f"[{name}] 获取结果句柄异常：{exc}")
            self._handle_attempt_failure(f"获取结果句柄异常：{exc}")
            return

        result_future.add_done_callback(self._on_result)

    def _on_feedback(self, feedback_msg) -> None:
        if self._finished or not self._point_active:
            return

        point = self._current_point
        if point is None:
            return

        distance = float(feedback_msg.feedback.distance_remaining)
        self.get_logger().info(
            f"[{point['name']}] 剩余距离 {distance:.2f} m",
            throttle_duration_sec=2.0,
        )

    def _on_result(self, future) -> None:
        if self._finished or not self._point_active:
            return

        self._clear_timeout_timer()
        self._point_active = False
        self._goal_handle = None

        point = self._current_point
        assert point is not None
        name = point["name"]

        try:
            wrapped_result = future.result()
            status = int(wrapped_result.status)
        except Exception as exc:  # noqa: BLE001 - no valid result means failure
            self.get_logger().error(f"[{name}] 获取导航结果异常：{exc}")
            self._handle_attempt_failure(f"获取导航结果异常：{exc}")
            return

        status_name = STATUS_NAMES.get(status, f"UNKNOWN({status})")

        if status == GoalStatus.STATUS_SUCCEEDED:
            # This is the ONLY place where a point is marked as reached.
            self.get_logger().info(
                f"[{name}] 第 {self._current_attempt} 次目标：成功（已到达）"
            )
            self._outcomes.append(
                {
                    "name": name,
                    "success": True,
                    "attempts": self._current_attempt,
                    "reason": "已到达",
                }
            )
            self._index += 1
            self._retries = 0
            self._send_current()
            return

        if status == GoalStatus.STATUS_CANCELED:
            if self._cancel_reason == "timeout":
                reason = "超时 watchdog 主动取消"
            else:
                reason = "被取消"
            self.get_logger().warning(
                f"[{name}] 第 {self._current_attempt} 次目标：取消（{reason}）"
            )
            self._handle_attempt_failure(reason)
            return

        reason = f"导航失败（{status_name}）"
        self.get_logger().error(
            f"[{name}] 第 {self._current_attempt} 次目标：失败（{status_name}）"
        )
        self._handle_attempt_failure(reason)

    def _handle_attempt_failure(self, reason: str) -> None:
        point = self._current_point
        assert point is not None
        name = point["name"]

        if self._retries < self._max_retries:
            self._retries += 1
            self.get_logger().warning(
                f"[{name}] 将在 {self._retry_interval_sec:.1f} s 后重试 "
                f"({self._retries}/{self._max_retries})"
            )
            self._schedule_retry()
            return

        attempts = self._retries + 1
        self.get_logger().error(
            f"[{name}] 点位最终结果：失败（{reason}），共尝试 {attempts} 次"
        )
        self._outcomes.append(
            {
                "name": name,
                "success": False,
                "attempts": attempts,
                "reason": reason,
            }
        )
        self._index += 1
        self._retries = 0

        if self._on_failure == "stop":
            self.get_logger().warning(
                "on_failure=stop，停止后续巡逻"
            )
            self._finish()
        else:
            self.get_logger().warning(
                "on_failure=skip，跳过该点并继续下一点"
            )
            self._send_current()

    def _schedule_retry(self) -> None:
        if self._retry_timer is not None:
            return
        # create_timer(0) is not a useful one-shot delay; use a tiny period.
        period = max(0.01, self._retry_interval_sec)
        self._retry_timer = self.create_timer(period, self._on_retry_timer)

    def _on_retry_timer(self) -> None:
        self._clear_retry_timer()
        if not self._finished:
            self._send_current()

    # ------------------------------------------------------------------
    # Timeout watchdog
    # ------------------------------------------------------------------
    def _arm_timeout(self) -> None:
        self._clear_timeout_timer()
        self._timeout_timer = self.create_timer(
            self._goal_timeout_sec, self._on_goal_timeout
        )

    def _on_goal_timeout(self) -> None:
        if (
            self._finished
            or not self._point_active
            or self._goal_handle is None
            or self._cancel_reason is not None
        ):
            return

        self._cancel_reason = "timeout"
        self._clear_timeout_timer()

        point = self._current_point
        assert point is not None
        self.get_logger().error(
            f"[{point['name']}] 超过 {self._goal_timeout_sec:.1f} s 未结束，"
            "请求取消当前目标"
        )

        try:
            cancel_future = self._goal_handle.cancel_goal_async()
        except Exception as exc:  # noqa: BLE001 - result callback will still report
            self.get_logger().error(
                f"[{point['name']}] 取消目标请求异常：{exc}，等待 Action 结果"
            )
            return

        cancel_future.add_done_callback(self._on_cancel_response)

    def _on_cancel_response(self, future) -> None:
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001 - not fatal; result callback follows
            self.get_logger().warning(f"取消响应异常：{exc}")
            return

        if response.goals_canceling:
            self.get_logger().warning("Nav2 已接受取消请求")
        else:
            self.get_logger().warning(
                "取消请求没有对应的活动目标，目标可能已经结束"
            )

    # ------------------------------------------------------------------
    # Helpers and summary
    # ------------------------------------------------------------------
    def _make_pose(self, point: Dict[str, Any]) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = self._frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = point["x"]
        pose.pose.position.y = point["y"]
        pose.pose.orientation.z = math.sin(point["yaw"] / 2.0)
        pose.pose.orientation.w = math.cos(point["yaw"] / 2.0)
        return pose

    def _finish(self) -> None:
        if self._finished:
            return

        self._finished = True
        self._point_active = False
        self._clear_start_timer()
        self._clear_retry_timer()
        self._clear_timeout_timer()

        total = len(self._points)
        succeeded = sum(1 for outcome in self._outcomes if outcome["success"])
        failed = [
            outcome["name"] for outcome in self._outcomes
            if not outcome["success"]
        ]
        outcome_by_name = {
            outcome["name"]: outcome for outcome in self._outcomes
        }

        self.get_logger().info("========== 巡逻结果 ==========")
        for point in self._points:
            outcome = outcome_by_name.get(point["name"])
            if outcome is None:
                self.get_logger().info(f"[{point['name']}] 未执行")
            elif outcome["success"]:
                self.get_logger().info(
                    f"[{point['name']}] 成功"
                    f"（{outcome['attempts']} 次尝试）"
                )
            else:
                self.get_logger().info(
                    f"[{point['name']}] 失败"
                    f"（{outcome['reason']}，{outcome['attempts']} 次尝试）"
                )

        if succeeded == total and not failed:
            self.get_logger().info(
                f"巡逻结束：成功 {succeeded}/{total}，全部巡逻成功"
            )
        else:
            failed_text = "、".join(failed) if failed else "无"
            self.get_logger().error(
                f"巡逻结束：成功 {succeeded}/{total}，"
                f"失败点：{failed_text}，巡逻未全部成功"
            )

    def _clear_start_timer(self) -> None:
        if self._start_timer is not None:
            self._start_timer.cancel()
            self._start_timer = None

    def _clear_retry_timer(self) -> None:
        if self._retry_timer is not None:
            self._retry_timer.cancel()
            self._retry_timer = None

    def _clear_timeout_timer(self) -> None:
        if self._timeout_timer is not None:
            self._timeout_timer.cancel()
            self._timeout_timer = None

    def destroy_node(self) -> bool:
        self._clear_start_timer()
        self._clear_retry_timer()
        self._clear_timeout_timer()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = PatrolNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
