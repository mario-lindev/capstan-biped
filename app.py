"""WSGI entry point for the joint simulator on Vercel and local servers."""
from html import escape
from math import isfinite
from urllib.parse import parse_qs
from src.capstan_biped.analysis import summarize
from src.capstan_biped.sim import simulate


def app(environ, start_response):
    if environ.get('PATH_INFO', '/') != '/':
        body = b'Not found'
        start_response('404 Not Found', [('Content-Type', 'text/plain; charset=utf-8'), ('Content-Length', str(len(body)))])
        return [body]
    params = parse_qs(environ.get('QUERY_STRING', ''))
    try:
        frequency = float(params.get('frequency', ['0.5'])[0])
        amplitude = float(params.get('amplitude', ['0.35'])[0])
        if not all(map(isfinite, (frequency, amplitude))) or not 0 <= frequency <= 5 or not 0 <= amplitude <= 1.5:
            raise ValueError('Frequency must be between 0 and 5 Hz and amplitude between 0 and 1.5 rad.')
        samples = simulate(duration=4, dt=.01, frequency=frequency, amplitude=amplitude)
        metrics = summarize(samples)
        points = ' '.join(f'{40 + s.time_s * 130:.1f},{100 - s.position_rad * 55:.1f}' for s in samples)
        target = ' '.join(f'{40 + s.time_s * 130:.1f},{100 - s.target_rad * 55:.1f}' for s in samples)
        content = f'''<section class="metrics"><div><small>RMS tracking error</small><strong>{metrics.rms_error_rad:.3f} <em>rad</em></strong></div><div><small>Peak joint torque</small><strong>{metrics.peak_torque_nm:.2f} <em>N·m</em></strong></div><div><small>Time saturated</small><strong>{metrics.saturation_fraction:.1%}</strong></div></section>
        <section class="chart"><div class="chart-head"><div><span class="eyebrow">JOINT RESPONSE</span><h2>Position over time</h2></div><p><span class="dot"></span> Joint &nbsp; <span class="dot muted"></span> Target</p></div><svg viewBox="0 0 600 220" role="img" aria-label="Joint position and target over four seconds"><path d="M40 100H560 M40 30H560 M40 170H560" stroke="#27383b" fill="none"/><polyline points="{target}" fill="none" stroke="#718589" stroke-width="2" stroke-dasharray="5 5"/><polyline points="{points}" fill="none" stroke="#b1fa71" stroke-width="3"/><text x="40" y="205">0 s</text><text x="535" y="205">4 s</text></svg></section>'''
        status = '200 OK'
    except (ValueError, OverflowError) as exc:
        frequency, amplitude = .5, .35
        content = f'<p class="error" role="alert">{escape(str(exc))}</p>'
        status = '400 Bad Request'
    html = f'''<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>CAPSTAN / BIPED</title><style>
    *{{box-sizing:border-box}}body{{margin:0;background:#0b1415;color:#f0f5ef;font:16px/1.5 system-ui,sans-serif}}main{{max-width:1100px;margin:auto;padding:32px 24px 64px}}header{{display:flex;justify-content:space-between;align-items:center;border-bottom:1px solid #263638;padding-bottom:22px}}.brand{{font-weight:800;letter-spacing:.12em;font-size:14px}}a{{color:#b1fa71;text-decoration:none}}.eyebrow{{color:#b1fa71;font-size:11px;letter-spacing:.18em;font-weight:700}}.hero{{padding:70px 0 36px}}h1{{font-size:clamp(42px,7vw,80px);line-height:1;letter-spacing:-.055em;margin:16px 0}}.hero p{{color:#a5b5b3;max-width:620px}}form{{display:flex;gap:14px;align-items:end;flex-wrap:wrap;margin:20px 0 28px}}label{{display:grid;gap:7px;font-size:12px;color:#b8c6c3}}input{{background:#152324;border:1px solid #3b5050;border-radius:7px;padding:12px;color:white;font:inherit;width:155px}}button{{background:#b1fa71;color:#0d1b12;border:0;border-radius:7px;font-weight:700;padding:14px 22px;cursor:pointer}}.metrics{{display:grid;grid-template-columns:repeat(3,1fr);gap:12px}}.metrics div,.chart{{background:#142223;border:1px solid #283a3b;border-radius:10px;padding:22px}}small{{display:block;color:#9bb0ad}}strong{{font-size:32px}}em{{font-size:14px;color:#a5b5b3;font-style:normal}}.chart{{margin-top:12px}}.chart-head{{display:flex;justify-content:space-between;flex-wrap:wrap}}h2{{margin:5px 0;font-size:22px}}.chart p{{color:#a5b5b3;font-size:12px}}.dot{{display:inline-block;width:8px;height:8px;border-radius:50%;background:#b1fa71}}.muted{{background:#718589}}svg{{width:100%;height:auto}}svg text{{fill:#91a5a2;font-size:12px}}footer{{margin-top:35px;color:#8da09d;font-size:13px}}.error{{color:#ffb3a7}}@media(max-width:600px){{.metrics{{grid-template-columns:1fr}}.hero{{padding-top:45px}}}}
    </style></head><body><main><header><div class="brand">◈ &nbsp; CAPSTAN / BIPED</div><a href="https://github.com/mario-lindev/capstan-biped">GitHub ↗</a></header><div class="hero"><span class="eyebrow">ROBOTICS / JOINT DYNAMICS</span><h1>Motion, by design.</h1><p>Explore the response of a capstan-driven joint. Adjust the reference motion and see how the controller tracks it.</p></div><form method="get"><label>Frequency (Hz)<input type="number" name="frequency" min="0" max="5" step="0.05" value="{frequency:g}" required></label><label>Amplitude (rad)<input type="number" name="amplitude" min="0" max="1.5" step="0.05" value="{amplitude:g}" required></label><button type="submit">Run simulation →</button></form>{content}<footer>Single-joint simulation · 4 second run · SI units</footer></main></body></html>'''.encode('utf-8')
    start_response(status, [('Content-Type', 'text/html; charset=utf-8'), ('Content-Length', str(len(html)))])
    return [html]

if __name__ == '__main__':
    from wsgiref.simple_server import make_server
    with make_server('127.0.0.1', 8000, app) as server:
        print('Open http://127.0.0.1:8000')
        server.serve_forever()
