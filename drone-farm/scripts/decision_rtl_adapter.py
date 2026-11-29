"""Bridge the ROS 2 decision command to a single PX4 SITL flight."""

import asyncio

from rtl_receiver import RtlReceiver


COMMAND_TOPIC = "/decision/command"


class DecisionRtlAdapter:
    def __init__(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        self.message_type = String
        self.receiver = RtlReceiver()
        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        try:
            self.node = rclpy.create_node("phong_sitl_rtl_adapter", context=self.context)
        except BaseException:
            self.context.try_shutdown()
            raise
        try:
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
        except BaseException:
            self.close()
            raise

    @property
    def decision_id(self):
        return self.receiver.decision_id

    def close(self):
        try:
            if hasattr(self, "executor"):
                self.executor.shutdown()
        finally:
            try:
                self.node.destroy_node()
            finally:
                self.context.try_shutdown()

    async def wait_for_command(self, airborne, touchdown):
        await airborne.wait()
        if touchdown.is_set():
            return False

        subscription = self.node.create_subscription(
            self.message_type, COMMAND_TOPIC, self._receive, 1
        )
        try:
            print(f"DECISION_RTL_READY={COMMAND_TOPIC}", flush=True)
            while self.decision_id is None and not touchdown.is_set():
                if not self.context.ok():
                    raise RuntimeError("ROS 2 stopped while waiting for a decision.")
                self.executor.spin_once(timeout_sec=0)
                if self.decision_id is not None:
                    return True
                await asyncio.sleep(0.02)
            return False
        finally:
            self.node.destroy_subscription(subscription)

    def _receive(self, msg):
        if self.receiver.accept(msg.data):
            print(f"DECISION_RTL_RECEIVED decision_id={self.decision_id}", flush=True)

    async def dispatch(self, drone):
        try:
            await self.receiver.dispatch(drone.action)
        except Exception as error:
            print(
                f"DECISION_RTL_MAVSDK decision_id={self.decision_id} "
                f"result=error error_type={type(error).__name__}",
                flush=True,
            )
            raise
        print(f"DECISION_RTL_MAVSDK decision_id={self.decision_id} result=accepted", flush=True)

    @staticmethod
    async def observe_mode(flight_modes):
        async with asyncio.timeout(20):
            async for mode in flight_modes:
                if mode.name == "RETURN_TO_LAUNCH":
                    return mode.name
        raise RuntimeError("Flight mode telemetry ended before RTL was observed.")
