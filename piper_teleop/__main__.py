import argparse
import asyncio
import json
import subprocess
import time
from pathlib import Path
from threading import Event

import numpy as np
from aiohttp import web

from .control import Controller
from .gripper import GripperControl
from .home import DEFAULT_HOME_RAD, HomeReturn
from .network import lan_address, tls_context
from .robot import FeedbackUnavailable, MockRobot, PiperRobot
from .rtc import RTCClient
from .servo import PERIOD
from .transport import BEACON_PERIOD, SampleClock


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
    rtc_tasks = set()
    rtc_clients = set()

    async def page(request):
        return web.FileResponse(
            Path(__file__).with_name("index.html"),
            headers={"Cache-Control": "no-store, max-age=0"},
        )

    async def ws_handler(request):
        nonlocal frame, client
        origin = request.headers.get("Origin")
        if origin is not None and origin != f"{request.scheme}://{request.host}":
            raise web.HTTPForbidden(text="Cross-origin control is not allowed.")
        if client is not None:
            print(
                "VR connection refused: another browser session is active", flush=True
            )
            raise web.HTTPConflict(text="Close the other Quest browser tab or session.")
        ws = web.WebSocketResponse(max_msg_size=4096, heartbeat=10)
        client = ws
        try:
            await ws.prepare(request)
        except BaseException:
            client = None
            raise
        await receive_samples(ws, f"WebSocket {request.remote}, {request.scheme}")
        return ws

    async def receive_samples(ws, label):
        nonlocal frame, client
        last_valid = None
        loss_reason = None
        clock = SampleClock()
        legacy = False
        last_sequence = -1
        xr_reference = None
        print(f"VR connected: {label}", flush=True)

        async def send_beacons():
            while not ws.closed:
                await ws.send_json(clock.issue())
                await asyncio.sleep(BEACON_PERIOD)

        beacons = asyncio.create_task(send_beacons())
        reference = interruption = time.monotonic()
        try:
            async for msg in ws:
                try:
                    f = json.loads(msg if isinstance(msg, str) else msg.data)
                    if not isinstance(f, dict):
                        raise TypeError("Expected JSON object")
                    now = time.monotonic()
                    if isinstance(ws, RTCClient):
                        seq = f.get("seq")
                        if type(seq) is not int or seq <= last_sequence:
                            continue
                        last_sequence = seq
                    if "xrReference" in f and f["xrReference"] != xr_reference:
                        xr_reference = f["xrReference"]
                        reference = interruption = now
                        last_valid = None
                        frame = None
                    try:
                        if "credit" not in f:
                            # Older cached pages use receive-time watchdogs. Keep them usable
                            # and explicitly report the missing transport age check.
                            if not f.get("lost") and not legacy:
                                print(
                                    "Legacy VR page: reload browser to enable timestamp checks",
                                    flush=True,
                                )
                                legacy = True
                            sampled_after = now
                        else:
                            sampled_after = clock.validate(f, now)
                    except ValueError as error:
                        if not f.get("lost"):
                            reason = str(error)
                            if reason != loss_reason:
                                print(reason, flush=True)
                            loss_reason = reason
                            interruption = now
                            frame = (
                                dict(last_valid, lost=True, reason=reason)
                                if last_valid
                                else None
                            )
                            continue
                        sampled_after = now
                    if f.get("lost"):
                        reason = str(f.get("reason", "WebXR tracking unavailable"))[
                            :100
                        ]
                        if reason != loss_reason:
                            print("VR tracking event:", reason, flush=True)
                        loss_reason = reason
                        interruption = now
                        if f.get("reset"):
                            reference = now
                        if f.get("reset") or last_valid is None:
                            frame = None
                            last_valid = None
                        else:
                            frame = dict(last_valid, lost=True, reason=reason)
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
                        received=sampled_after,
                        arrival=now,
                    )
                    if last_valid is None:
                        print("First valid VR pose received", flush=True)
                    if last_valid is not None:
                        gap = f["arrival"] - last_valid["arrival"]
                        if gap > 0.15:
                            interruption = now
                            print(f"VR packet gap: {gap * 1000:.0f} ms", flush=True)
                    if loss_reason is not None:
                        print("VR tracking recovered", flush=True)
                    loss_reason = None
                    f.update(reference=reference, interruption=interruption)
                    last_valid = f
                    frame = f
                except (ValueError, TypeError, KeyError) as error:
                    print(f"Invalid VR frame: {error}", flush=True)
                    reference = interruption = time.monotonic()
                    frame = None
        finally:
            beacons.cancel()
            await asyncio.gather(beacons, return_exceptions=True)
            print(f"VR disconnected: {label}", flush=True)
            frame = None
            client = None

    async def rtc_offer(request):
        nonlocal client
        from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription

        origin = request.headers.get("Origin")
        if origin is not None and origin != f"{request.scheme}://{request.host}":
            raise web.HTTPForbidden()
        if client is not None:
            raise web.HTTPConflict(text="Close the other Quest browser session.")
        offer = await request.json()
        if client is not None:
            raise web.HTTPConflict()
        peer = RTCPeerConnection(RTCConfiguration(iceServers=[]))
        rtc = RTCClient(peer)
        rtc_clients.add(rtc)
        client = rtc
        ready = asyncio.Event()

        @peer.on("datachannel")
        def on_channel(channel):
            if (
                channel.label != "teleop"
                or channel.ordered
                or channel.maxRetransmits != 0
                or rtc.channel is not None
            ):
                channel.close()
                return
            rtc.attach(channel)
            ready.set()

        @peer.on("connectionstatechange")
        async def state_changed():
            if peer.connectionState in ("failed", "closed"):
                rtc.finish()
                ready.set()

        async def session():
            nonlocal client, frame
            try:
                await asyncio.wait_for(ready.wait(), timeout=12)
                if not rtc.closed:
                    print("WebRTC UDP data channel ready", flush=True)
                    await receive_samples(rtc, f"WebRTC {request.remote}")
            except TimeoutError:
                print("WebRTC connection timeout", flush=True)
            finally:
                await rtc.close()
                rtc_clients.discard(rtc)
                if client is rtc:
                    frame = None
                    client = None

        try:
            await peer.setRemoteDescription(
                RTCSessionDescription(sdp=offer["sdp"], type=offer["type"])
            )
            await peer.setLocalDescription(await peer.createAnswer())
        except BaseException:
            await rtc.close()
            rtc_clients.discard(rtc)
            client = None
            raise
        task = asyncio.create_task(session())
        rtc_tasks.add(task)
        task.add_done_callback(rtc_tasks.discard)
        return web.json_response(
            {"sdp": peer.localDescription.sdp, "type": peer.localDescription.type}
        )

    app = web.Application()
    app.router.add_get("/", page)
    app.router.add_get("/ws", ws_handler)
    app.router.add_post("/offer", rtc_offer)
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", args.port).start()
    print(f"Quest URL http://localhost:{args.port}  real={args.real}", flush=True)
    if not args.usb_only:
        address = args.lan_ip or lan_address()
        if address:
            try:
                await web.TCPSite(
                    runner, address, args.https_port, ssl_context=tls_context(address)
                ).start()
                print(
                    f"Quest Wi-Fi URL https://{address}:{args.https_port}",
                    flush=True,
                )
            except (
                OSError,
                ValueError,
                RuntimeError,
                subprocess.CalledProcessError,
            ) as error:
                print(
                    f"Wireless setup failed: {error}. USB remains available.",
                    flush=True,
                )
        else:
            print("No LAN address found. USB remains available.", flush=True)
    stop = Event()
    worker = asyncio.create_task(
        asyncio.to_thread(
            control_loop,
            robot,
            controller,
            home,
            gripper,
            lambda: frame,
            stop,
            args.real,
        )
    )
    try:
        while not worker.done():
            await asyncio.wait([worker], timeout=1)
            if client is not None and not client.closed:
                try:
                    await client.send_str(controller.message)
                except ConnectionError:
                    pass
    finally:
        stop.set()
        try:
            await worker
        finally:
            robot.close()
            await asyncio.gather(
                *(rtc.close() for rtc in rtc_clients.copy()), return_exceptions=True
            )
            await asyncio.gather(*rtc_tasks.copy(), return_exceptions=True)
            await runner.cleanup()


def control_loop(robot, controller, home, gripper, latest, stop, real):
    last = time.monotonic()
    report = last
    feedback_error = None
    deadline = last
    mode = None
    sent = missed = 0
    next_grip = last
    reference = interruption = None
    while not stop.is_set():
        if stop.wait(max(0.0, deadline - time.monotonic())):
            return
        now = time.monotonic()
        if now - deadline >= PERIOD:
            skipped = int((now - deadline) / PERIOD)
            missed += skipped
            deadline += skipped * PERIOD
        deadline += PERIOD
        frame = latest()
        if frame is not None and "reference" in frame:
            if frame["reference"] != reference:
                controller.basis = None
                controller.stick_down = bool(frame["stick"])
                reference = frame["reference"]
            if frame["interruption"] != interruption:
                controller.reject("VR input interrupted. Release Grip.")
                controller.input_paused = True
                home.reset()
                gripper.reset()
                interruption = frame["interruption"]
        home_command = None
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

            feedback_error = error
            last = now
            mode = None
            stop.wait(0.05)
            continue
        if feedback_error is not None:
            print("CAN feedback recovered. Recalibrate before following.", flush=True)
            feedback_error = None
            last = now
            # Ignore any held buttons until a fresh release.
            controller.stick_down = bool(frame and frame["stick"])
        status = getattr(robot, "arm_status", 0)
        dt = min(max(now - last, 0.000001), PERIOD)
        if status or now - last > 0.05:
            mode = None
            controller.reject(
                f"Arm status {status}" if status else "Servo timeout. Release Grip."
            )
            home.reset()
            if now - report >= 1:
                print(controller.message, flush=True)
                report = now
            last = now
            if frame and frame["a"] and frame["b"]:
                controller.stopped = True
            continue
        if frame is not None and frame.get("lost"):
            home.reset()
        home_command, consume, message = (
            home.update(frame, now, joints, dt)
            if not controller.stopped and not (frame and frame.get("lost"))
            else (None, False, None)
        )
        if consume:
            controller.reject(message)
            command = None
        else:
            command = controller.step(frame, actual, width, dt)
        last = now
        new_mode = (
            "home"
            if home_command is not None
            else "follow"
            if command is not None
            else None
        )
        if real and mode != new_mode:
            robot.servo.reset()
        mode = new_mode
        if mode:
            try:
                if real:
                    published = robot.publish(
                        dt,
                        expires=min(now + 0.02, frame["received"] + 0.15),
                        home=home.target if consume else None,
                        pose=None if consume else command[0],
                    )
                    if not published:
                        continue
                    sent += 1
                elif consume:
                    robot.command_joints(home_command)
                else:
                    robot.command(*command)
            except ValueError as error:
                mode = None
                home.reset()
                controller.reject(str(error))
                print(error, flush=True)
                continue
        fresh = (
            frame is not None
            and not frame.get("lost")
            and time.monotonic() - frame["received"] <= 0.15
        )
        if not fresh or controller.stopped:
            gripper.reset()
        elif (
            controller.basis is not None
            and not controller.input_paused
            and not consume
            and now >= next_grip
        ):
            next_grip = now + 0.009
            grip_command = gripper.step(frame, width, robot.gripper_force, 0.01)
            robot.command_gripper(*grip_command)
        if now - report >= 1:
            print(
                "pose",
                actual.round(3),
                "grip",
                round(width, 3),
                "mode",
                mode,
                "JS Hz",
                round(sent / (now - report), 1),
                "missed",
                missed,
                "VR age bound ms",
                round((now - frame["received"]) * 1000, 1) if frame else None,
                controller.message,
                flush=True,
            )
            sent = missed = 0
            report = now


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--real", action="store_true")
    p.add_argument("--check", action="store_true")
    p.add_argument("--channel", default="can0")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--https-port", type=int, help="LAN HTTPS port (defaults to --port)")
    p.add_argument("--lan-ip", help="Host LAN IPv4 address (auto detected by default)")
    p.add_argument("--usb-only", action="store_true", help="Disable LAN HTTPS access")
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
    if args.https_port is None:
        args.https_port = args.port
    if not 0 < args.gripper_width <= 0.1:
        p.error("--gripper-width must be in (0, 0.1]")
    try:
        asyncio.run(run(args))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
