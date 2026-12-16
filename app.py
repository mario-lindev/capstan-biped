"""WSGI entry point: the project page and the joint simulator, on Vercel and local servers.

    python app.py            # then open http://127.0.0.1:8000
"""
import json
import mimetypes
from math import isfinite
from pathlib import Path
from urllib.parse import parse_qs

from src.capstan_biped.model import Transmission
from src.capstan_biped.rope import simulate_elastic

PUBLIC = (Path(__file__).parent / 'public').resolve()
LIMITS = {                       # name: (default, lowest, highest, unit)
    'frequency': (0.8, 0.0, 1.5, 'Hz'),
    'amplitude': (0.6, 0.0, 1.0, 'rad'),
    'pretension': (150.0, 10.0, 400.0, 'N'),
    'load': (6.0, 0.0, 14.0, 'N m'),
}
mimetypes.add_type('font/woff2', '.woff2')
mimetypes.add_type('image/webp', '.webp')


def simulate(params):
    """Run the elastic joint model for four seconds and return plain numbers for the page."""
    values = {}
    for name, (default, low, high, unit) in LIMITS.items():
        try:
            value = float(params.get(name, [default])[0])
        except ValueError:
            raise ValueError(f'{name} must be a number') from None
        if not isfinite(value) or not low <= value <= high:
            raise ValueError(f'{name} must be between {low:g} and {high:g} {unit}')
        values[name] = value
    ends = params.get('ends', ['anchored'])[0]
    if ends not in ('anchored', 'free'):
        raise ValueError('ends must be anchored or free')
    drive = Transmission(anchored=ends == 'anchored', pretension_n=values['pretension'])
    weight = values['load']
    samples = simulate_elastic(duration=4, dt=.0004, frequency=values['frequency'], amplitude=values['amplitude'],
                               drive=drive, record_every=20,
                               load_nm=lambda t: -weight * min(1, t / .4))      # eased on, as a leg would load it
    slip = max(abs(s.deflection_rad) for s in samples)
    lowest = min(min(s.tight_n, s.slack_n) for s in samples)
    error = (sum((s.target_rad - s.joint_rad) ** 2 for s in samples) / len(samples)) ** .5 * 57.2958
    state = ('slips' if slip > .02 and ends == 'free' else 'slack' if lowest <= 1
             else 'overloaded' if error > 15 else 'taut')
    return {
        'state': state, 'ratio': drive.ratio, 'ends': ends, **values,
        'lowest_tension_n': round(lowest, 1), 'highest_tension_n': round(max(max(s.tight_n, s.slack_n) for s in samples), 1),
        'peak_torque_nm': round(max(abs(s.joint_torque_nm) for s in samples), 2),
        'mismatch_deg': round(slip * 57.2958, 2),
        'rms_error_deg': round(error, 2),
        'time': [round(s.time_s, 3) for s in samples], 'target': [round(s.target_rad, 4) for s in samples],
        'joint': [round(s.joint_rad, 4) for s in samples], 'motor': [round(s.motor_rad, 3) for s in samples],
        'tight': [round(s.tight_n, 1) for s in samples], 'slack': [round(s.slack_n, 1) for s in samples],
    }


def static(path):
    """File under public/ for a request path, or None. Never leaves that folder."""
    target = (PUBLIC / (path.lstrip('/') or 'index.html')).resolve()
    return target if target.is_relative_to(PUBLIC) and target.is_file() else None


def app(environ, start_response):
    def reply(status, kind, body, *headers):
        start_response(status, [('Content-Type', kind), ('Content-Length', str(len(body))), *headers])
        return [b''] if environ.get('REQUEST_METHOD') == 'HEAD' else [body]

    path = environ.get('PATH_INFO', '/')
    if path == '/api/simulate':
        try:
            status, result = '200 OK', simulate(parse_qs(environ.get('QUERY_STRING', '')))
        except (ValueError, OverflowError) as exc:
            status, result = '400 Bad Request', {'error': str(exc)}
        return reply(status, 'application/json; charset=utf-8', json.dumps(result, allow_nan=False).encode())
    found = static(path)
    if not found:
        return reply('404 Not Found', 'text/plain; charset=utf-8', b'Not found')
    kind = mimetypes.guess_type(found.name)[0] or 'application/octet-stream'
    if kind.startswith('text/') or kind.endswith('javascript'):
        kind += '; charset=utf-8'
    body, size, span = found.read_bytes(), found.stat().st_size, environ.get('HTTP_RANGE', '')
    if span.startswith('bytes=') and ',' not in span:        # browsers need ranges to seek in video
        first, _, last = span[6:].partition('-')
        try:
            start = int(first) if first else max(0, size - int(last))
            end = min(int(last), size - 1) if first and last else size - 1
        except ValueError:
            start, end = 0, size - 1
        if start > end:
            return reply('416 Range Not Satisfiable', 'text/plain', b'', ('Content-Range', f'bytes */{size}'))
        return reply('206 Partial Content', kind, body[start:end + 1], ('Content-Range', f'bytes {start}-{end}/{size}'), ('Accept-Ranges', 'bytes'))
    return reply('200 OK', kind, body, ('Accept-Ranges', 'bytes'), ('Cache-Control', 'public, max-age=86400' if path.startswith(('/fonts/', '/vendor/')) else 'no-cache'))


if __name__ == '__main__':
    from socketserver import ThreadingMixIn
    from wsgiref.simple_server import WSGIRequestHandler, WSGIServer, make_server

    class Server(ThreadingMixIn, WSGIServer):
        daemon_threads = True

    class Quiet(WSGIRequestHandler):
        def log_message(self, *args):
            pass

    with make_server('127.0.0.1', 8000, app, server_class=Server, handler_class=Quiet) as server:
        print('Open http://127.0.0.1:8000')
        server.serve_forever()
