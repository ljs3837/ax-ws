"""Run schema-constrained inference using a local model or configured command."""

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
from time import monotonic
from urllib.request import ProxyHandler, Request, build_opener

from .planning import SCHEMA

PROMPT = Path(__file__).with_name('PROMPT.md').read_text(encoding='utf-8')
MAX_REQUEST_BYTES = 2 * 1024 * 1024
MAX_RESPONSE_BYTES = 256_000


def _unique_fields(pairs):
    fields = {}
    for key, value in pairs:
        if key in fields:
            raise ValueError(f'Duplicate field in inference response: {key}')
        fields[key] = value
    return fields


def _reject_constant(value):
    raise ValueError(f'The inference response contains a non-JSON constant: {value}')


def _decode(raw):
    if isinstance(raw, str):
        raw = raw.encode('utf-8')
    if len(raw) > MAX_RESPONSE_BYTES:
        raise ValueError('Inference draft exceeds the permitted size')
    return json.loads(raw, object_pairs_hook=_unique_fields, parse_constant=_reject_constant)


def _json_values(value):
    if isinstance(value, dict):
        return {key: _json_values(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_json_values(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def _request(payload):
    raw = json.dumps(_json_values(payload), allow_nan=False).encode('utf-8')
    if len(raw) > MAX_REQUEST_BYTES:
        raise ValueError('Inference context exceeds the permitted size')
    return raw


def _terminate(process):
    if os.name == 'posix':
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    else:
        process.kill()


def _external(command, payload, timeout):
    output = bytearray()
    errors = []
    with tempfile.TemporaryFile() as incoming:
        incoming.write(_request(payload))
        incoming.seek(0)
        deadline = monotonic() + timeout
        with subprocess.Popen(command, stdin=incoming, stdout=subprocess.PIPE,
                              stderr=subprocess.DEVNULL, bufsize=0,
                              start_new_session=os.name == 'posix') as process:
            def read_output():
                try:
                    while len(output) <= MAX_RESPONSE_BYTES:
                        chunk = os.read(process.stdout.fileno(), min(16384, MAX_RESPONSE_BYTES + 1 - len(output)))
                        if not chunk:
                            return
                        output.extend(chunk)
                    _terminate(process)
                except (OSError, ValueError) as error:
                    errors.append(error)

            reader = threading.Thread(target=read_output, name='e1_inference_stdout', daemon=True)
            reader.start()
            try:
                code = process.wait(timeout=max(0., deadline - monotonic()))
                reader.join(timeout=max(0., deadline - monotonic()))
                if reader.is_alive():
                    raise subprocess.TimeoutExpired(command, timeout)
            except subprocess.TimeoutExpired:
                _terminate(process)
                raise
    if len(output) > MAX_RESPONSE_BYTES:
        raise ValueError('Inference draft exceeds the permitted size')
    if errors:
        raise errors[0]
    if code:
        raise subprocess.CalledProcessError(code, command)
    return _decode(output)


def infer(command, model, payload, timeout):
    if model and not command:
        body = dict(model=model, stream=False, format=SCHEMA, options={'temperature': 0},
                    messages=[{'role': 'system', 'content': PROMPT},
                              {'role': 'user', 'content': _request(
                                  {key: payload[key] for key in ('schema', 'context', 'snapshot')}).decode('utf-8')}])
        request = Request('http://127.0.0.1:11434/api/chat', data=_request(body),
                          headers={'Content-Type': 'application/json'})
        with build_opener(ProxyHandler({})).open(request, timeout=timeout) as response:
            raw = response.read(MAX_RESPONSE_BYTES + 1)
        answer = _decode(raw)
        return _decode(answer['message']['content'])
    if not command:
        return {'decision': 'NO_ACTION', 'snapshot_id': payload['snapshot']['snapshot_id'],
                'explanation': 'No inference adapter configured'}
    return _external(command, payload, timeout)
