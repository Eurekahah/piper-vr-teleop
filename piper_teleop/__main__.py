import argparse
import asyncio
import json
import time
from pathlib import Path

import numpy as np
from aiohttp import web

from .control import Controller
from .gripper import GripperControl
from .home import DEFAULT_HOME_RAD, HomeReturn
from .robot import FeedbackUnavailable, MockRobot, PiperRobot


async def run(args):
    robot = PiperRobot(args.channel) if args.real or args.check else MockRobot()
    if args.real or args.check:
        try:
            deadline = time.monotonic() + 5
            while True:
                try:
                    robot.read()
                    break
                except FeedbackUnavailable as error:
                    if time.monotonic() >= deadline:
                        raise RuntimeError(
                            f"No valid startup feedback on {args.channel}: {error}"
                        ) from error
                    await asyncio.sleep(0.05)
            print("CAN feedback ready", flush=True)
            if args.check:
                print(robot.arm.get_firmware(), robot.read())
        except BaseException:
            robot.close()
            raise
        if args.check:
            robot.close()
            return
    controller = Controller(args.lower, args.upper)
    home = HomeReturn(np.deg2rad(args.home_deg))
    gripper = GripperControl(args.gripper_width)
    if args.real and (
        np.any(home.target < robot.limits[:, 0])
        or np.any(home.target > robot.limits[:, 1])
    ):
        robot.close()
        raise ValueError("Home position exceeds SDK joint limits")
    frame = None
    client = None

    async def page(request):
        return web.FileResponse(Path(__file__).with_name("index.html"))

    async def ws_handler(request):
        nonlocal frame, client
        if client is not None:
            raise web.HTTPConflict()
        ws = web.WebSocketResponse(max_msg_size=4096, heartbeat=2)
        await ws.prepare(request)
        client = ws
        try:
            async for msg in ws:
                try:
                    f = json.loads(msg.data)
                    if f.get("lost"):
                        frame = None
                        continue
                    p = np.asarray(f["position"], dtype=float)
                    q = np.asarray(f["rotation"], dtype=float)
                    if (
                        p.shape != (3,)
                        or q.shape != (4,)
                        or not np.isfinite(p).all()
                        or not np.isfinite(q).all()
                        or not 0.99 < np.linalg.norm(q) < 1.01
                    ):
                        raise ValueError("Invalid pose")
                    if (
                        any(type(f[k]) is not bool for k in ("grip", "a", "b"))
                        or not 0 <= f["trigger"] <= 1
                    ):
                        raise ValueError("Invalid buttons")
                    forward = np.asarray(f["forward"], dtype=float)
                    if (
                        forward.shape != (3,)
                        or not np.isfinite(forward).all()
                        or not 0.99 < np.linalg.norm(forward) < 1.01
                    ):
                        raise ValueError("Invalid pointing direction")
                    if type(f["stick"]) is not bool or not -1 <= f["axis"] <= 1:
                        raise ValueError("Invalid stick")
                    f.update(
                        position=p,
                        rotation=q,
                        forward=forward,
                        received=time.monotonic(),
                    )
                    frame = f
                except (ValueError, TypeError, KeyError):
                    frame = None
        finally:
            frame = None
            client = None
        return ws

    app = web.Application()
    app.router.add_get("/", page)
    app.router.add_get("/ws", ws_handler)
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", args.port).start()
    print(f"Quest URL http://localhost:{args.port}  real={args.real}", flush=True)
    last = time.monotonic()
    previous_status = 0
    report = last
    feedback_error = None
    try:
        while True:
            now = time.monotonic()
            try:
                actual, joints, width = robot.read()
            except FeedbackUnavailable as error:
                if frame and frame["a"] and frame["b"]:
                    controller.stopped = True
                controller.reject(
                    "CAN feedback lost. Release Grip and recalibrate after recovery."
                )
                controller.basis = None
                controller.stick_down = bool(frame and frame["stick"])
                home.reset()
                gripper.reset()
                if feedback_error is None or now - report >= 1:
                    print(str(error), flush=True)
                    report = now
                    if client is not None:
                        await client.send_str(controller.message)
                feedback_error = error
                last = now
                await asyncio.sleep(0.05)
                continue
            if feedback_error is not None:
                print(
                    "CAN feedback recovered. Recalibrate before following.", flush=True
                )
                feedback_error = None
                last = now
                # Ignore any held buttons until a fresh release.
                controller.stick_down = bool(frame and frame["stick"])
            status = getattr(robot, "arm_status", 0)
            if status and status != previous_status:
                controller.reject(
                    f"Arm rejected target (status {status}). Release Grip and retry."
                )
            if status and status != previous_status and home.active:
                home.reset()
            previous_status = status
            dt = min(now - last, 0.02)
            home_command, consume, message = (
                home.update(frame, now, joints, dt)
                if not controller.stopped
                else (None, False, None)
            )
            if consume:
                controller.reject(message)
                command = None
                if home_command is not None:
                    try:
                        robot.command_joints(home_command)
                    except ValueError as error:
                        home.reset()
                        controller.reject(str(error))
            else:
                command = controller.step(frame, actual, width, dt)
            last = now
            if command is not None:
                try:
                    robot.command(*command)
                except ValueError as error:
                    controller.reject(str(error))
            fresh = frame is not None and now - frame["received"] <= 0.15
            if not fresh or controller.stopped or (fresh and frame["a"] and frame["b"]):
                gripper.reset()
            elif controller.basis is not None and not consume and not home.active:
                grip_command = gripper.step(frame, width, robot.gripper_force, dt)
                robot.command_gripper(*grip_command)
            if now - report > 1:
                print(
                    "pose",
                    actual.round(3),
                    "grip",
                    round(width, 3),
                    "VR",
                    frame is not None,
                    "active",
                    command is not None,
                    flush=True,
                )
                if client is not None:
                    await client.send_str(controller.message)
                report = now
            await asyncio.sleep(max(0, 0.01 - (time.monotonic() - now)))
    finally:
        await runner.cleanup()
        robot.close()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--real", action="store_true")
    p.add_argument("--check", action="store_true")
    p.add_argument("--channel", default="can0")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument(
        "--home-deg",
        nargs=6,
        type=float,
        default=np.rad2deg(DEFAULT_HOME_RAD).tolist(),
        help="Stowed joint angles in degrees (default: 0, 28.65, -28.65, 0, 0, 0)",
    )
    p.add_argument(
        "--gripper-width",
        type=float,
        default=0.1,
        help="Maximum gripper aperture in meters (measured firmware setting: 0.1)",
    )
    p.add_argument("--lower", nargs=3, type=float, default=[-0.05, -0.15, 0.22])
    p.add_argument("--upper", nargs=3, type=float, default=[0.35, 0.15, 0.45])
    args = p.parse_args()
    if not 0 < args.gripper_width <= 0.1:
        p.error("--gripper-width must be in (0, 0.1]")
    asyncio.run(run(args))


if __name__ == "__main__":
    main()
