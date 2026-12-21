"""Unordered WebRTC transport for low-latency LAN controller samples."""

import asyncio
import json


class RTCClient:
    def __init__(self, peer):
        self.peer = peer
        self.channel = None
        self.queue = asyncio.Queue(maxsize=64)
        self.closed = False
        self.close_task = None

    def attach(self, channel):
        self.channel = channel

        @channel.on("message")
        def on_message(message):
            if self.closed or not isinstance(message, str) or len(message) > 4096:
                return
            if self.queue.full():
                self.queue.get_nowait()
            self.queue.put_nowait(message)

        @channel.on("close")
        def on_close():
            self.finish()

    def finish(self):
        if not self.closed:
            self.closed = True
            while not self.queue.empty():
                self.queue.get_nowait()
            self.queue.put_nowait(None)

    async def send_str(self, message):
        if self.closed or self.channel is None or self.channel.readyState != "open":
            return
        if self.channel.bufferedAmount == 0:
            self.channel.send(message)

    async def send_json(self, message):
        await self.send_str(json.dumps(message))

    async def __aiter__(self):
        while True:
            message = await self.queue.get()
            if message is None:
                return
            yield message

    async def close(self):
        self.finish()
        if self.close_task is None:
            self.close_task = asyncio.create_task(self.peer.close())
        await asyncio.shield(self.close_task)
