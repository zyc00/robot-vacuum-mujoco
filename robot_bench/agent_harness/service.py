"""Budgeted localhost API around the unchanged contact-v2 evaluator."""
import asyncio
from concurrent.futures import ThreadPoolExecutor
import copy
import secrets
import time

from aiohttp import web

from .codex import save


class Service:
    def __init__(self, output, plan, *, final=False, factory=None):
        self.output, self.plan, self.final = output, plan, final
        self.factory = factory
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='contact-harness')
        self.lock = asyncio.Lock()
        self.evaluation = self.runner = None
        self.resets = 0
        self.case = None
        self.case_reset = False
        self.deadline = None
        self.closed = False
        self.rejections = []

    async def _thread(self, function, *args):
        return await asyncio.get_running_loop().run_in_executor(self.executor, function, *args)

    async def __aenter__(self):
        from robot_bench.contact_server import ContactEvaluation, live_class
        self.output.mkdir(parents=True, exist_ok=False)
        try:
            factory = self.factory or (live_class() if self.plan['renderer'] == 'rtx' else ContactEvaluation)
            self.evaluation = await self._thread(factory, self.output)
            save(self.output / 'source_hashes.json', self.evaluation.fingerprint)
            token = secrets.token_urlsafe(24)
            app = web.Application(client_max_size=64 * 1024)
            app.router.add_post(f'/{token}/api', self.handle)
            self.runner = web.AppRunner(app)
            await self.runner.setup()
            await web.TCPSite(self.runner, '127.0.0.1', 0).start()
            port = self.runner.addresses[0][1]
            self.connection = {'url': f'http://127.0.0.1:{port}/{token}/api'}
            save(self.output / 'connection.json', self.connection)
            return self
        except BaseException:
            await self.__aexit__(None, None, None)
            raise

    async def __aexit__(self, *exc):
        self.closed = True
        if self.runner:
            await self.runner.cleanup()
        if self.evaluation is not None:
            async with self.lock:
                await self._thread(self.evaluation.finish)
                if self.evaluation.renderer is not None:
                    await self._thread(self.evaluation.renderer.close)
            save(self.output / 'gateway.json', {'resets': self.resets, 'rejections': self.rejections})
        self.executor.shutdown(wait=True)

    def assign(self, case):
        if not self.final or case not in self.plan['cases']:
            raise ValueError('Invalid final case assignment')
        self.case, self.case_reset = case, False

    async def host(self, message):
        async with self.lock:
            return await self._thread(self.evaluation.command, copy.deepcopy(message))

    async def dispatch(self, message):
        async with self.lock:
            if not isinstance(message, dict):
                raise ValueError('Expected a JSON object')
            command = message.get('command')
            if self.closed:
                raise ValueError('Session is closed')
            if command not in ('info', 'observe', 'reset', 'ik', 'move', 'render', 'finish'):
                raise ValueError('Only info/observe/reset/ik/move/render/finish are allowed')
            if self.deadline is not None and time.monotonic() >= self.deadline and command != 'finish':
                raise ValueError('Development wall-time budget exhausted')
            if command == 'reset':
                if message.get('case') not in self.plan['cases']:
                    raise ValueError('Case is outside the experiment plan')
                if self.final and (self.case_reset or message.get('case') != self.case):
                    raise ValueError('Final evaluation allows one reset of the assigned case')
                if not self.final and self.resets >= self.plan['budgets']['development_episodes']:
                    raise ValueError('Development episode budget exhausted')
            if self.final and self.case is None:
                raise ValueError('No final case assigned')
            result = await self._thread(self.evaluation.command, copy.deepcopy(message))
            if command == 'reset':
                self.resets += 1
                self.case_reset = True
            if command == 'info':
                result.update(cases=self.plan['cases'], development_episode_limit=self.plan['budgets']['development_episodes'],
                              state_observation='privileged state; not vision-only')
            return result

    async def handle(self, request):
        try:
            message = await request.json()
            return web.json_response({'ok': True, 'result': await self.dispatch(message)})
        except (ValueError, TypeError, KeyError) as error:
            # Record protocol violations without arbitrary request/body content.
            self.rejections.append({'case': self.case, 'error_type': type(error).__name__})
            return web.json_response({'ok': False, 'error': str(error)}, status=400)
