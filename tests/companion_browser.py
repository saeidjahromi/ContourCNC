"""Loopback-only browser check against companion_tests serve (never hardware)."""
import json, pathlib, sys, time, ssl, urllib.request
from urllib.parse import urlsplit
from playwright.sync_api import sync_playwright
from websockets.sync.client import connect

session_path=pathlib.Path(sys.argv[1]);out=pathlib.Path(sys.argv[2]);out.mkdir(parents=True,exist_ok=True)
session=json.loads(session_path.read_text(encoding='utf-8-sig'));url=session['url']
assert urlsplit(url).scheme=='https' and urlsplit(url).hostname=='127.0.0.1' and urlsplit(url).port==8879, 'This harness is loopback only'
base=url.split('#')[0].rstrip('/')
certificate=pathlib.Path(session['scratch'])/'companion'/'https-127.0.0.1.cer'
# Socket-local trust from the fixture's public certificate. No machine trust
# store changes. Chromium viewport checks below remain a separate TLS bypass.
ctx=ssl.create_default_context(cadata=ssl.DER_cert_to_PEM_cert(certificate.read_bytes()))
with urllib.request.urlopen(base,context=ctx,timeout=5) as response:
    assert response.status==200
evidence={'strict_python_tls_passed':True};messages=[]
try:
    with connect(base.replace('https:','wss:')+'/live',ssl=ctx,origin='https://wrong.invalid'):
        raise AssertionError('Cross-origin WebSocket accepted')
except Exception as exc:
    assert '403' in str(exc),repr(exc)
    evidence['cross_origin_rejected']=True
with connect(base.replace('https:','wss:')+'/live',ssl=ctx,origin=base) as ws:
    ws.send(json.dumps({'type':'auth','token':'wrong'}))
    try: reply=ws.recv(timeout=3)
    except Exception: evidence['wrong_token_rejected']=True
    else: raise AssertionError('Wrong token accepted: '+repr(reply))
time.sleep(.2)
with sync_playwright() as p:
    browser=p.chromium.launch(headless=True)
    context=browser.new_context(ignore_https_errors=True,viewport={'width':1024,'height':768},device_scale_factor=1,has_touch=True)
    page=context.new_page();errors=[]
    page.on('pageerror',lambda e:errors.append(str(e)))
    page.on('websocket',lambda ws:ws.on('framereceived',lambda payload:messages.append(payload)))
    page.goto(url,wait_until='networkidle')
    page.wait_for_function("() => document.querySelector('#connection').textContent.startsWith('Connected · reading')",timeout=10000)
    page.wait_for_timeout(3000)
    assert page.locator('#reset').is_enabled(),'Connection expired unexpectedly'
    before=float(page.locator('#wx').inner_text())
    page.locator('[data-axis="X+"]').click()
    page.wait_for_function(f"() => Number(document.querySelector('#wx').textContent) === {before+1}")
    page.wait_for_function("() => !document.querySelector('[data-axis=\"X+\"]').disabled")
    page.wait_for_timeout(1000)
    assert float(page.locator('#wx').inner_text())==before+1
    evidence['one_tap_one_step']=True
    page.screenshot(path=str(out/'ipad-dark.png'),full_page=True)
    page.locator('#theme').click()
    page.screenshot(path=str(out/'ipad-light.png'),full_page=True)
    page.set_viewport_size({'width':768,'height':1024})
    page.screenshot(path=str(out/'ipad-portrait.png'),full_page=True)
    assert page.evaluate('document.documentElement.scrollWidth<=innerWidth'),'Portrait horizontal overflow'
    page.set_viewport_size({'width':390,'height':844})
    assert page.evaluate('document.documentElement.scrollWidth<=innerWidth'),'Phone horizontal overflow'
    page.screenshot(path=str(out/'phone-light.png'),full_page=True)
    page.locator('#probe').click()
    assert page.locator('#confirm-probe').is_disabled()
    for b in page.locator('.check').all(): b.click()
    assert page.locator('#confirm-probe').is_enabled()
    page.locator('#confirm-probe').click()
    page.wait_for_timeout(300)
    # Abrupt page loss: no browser-side Stop is sent. PC owns the cancellation.
    page.close();time.sleep(3)
    page=context.new_page();page.goto(url,wait_until='networkidle')
    page.wait_for_function("() => document.querySelector('#connection').textContent.startsWith('Connected · reading')",timeout=10000)
    page.wait_for_timeout(500)
    assert page.locator('#probe').is_disabled(),'Probe control loss did not disable motion'
    evidence['probe_browser_loss_disables']=True
    page.locator('#reset').click();page.wait_for_timeout(500)
    page.locator('#reset').click();page.wait_for_timeout(500)
    assert page.locator('#probe').is_disabled(),'Repeated Reset re-enabled motion'
    evidence['reset_one_way']=True
    evidence['page_errors']=errors
    assert not errors,errors
    states=[json.loads(m) for m in messages if isinstance(m,str) and json.loads(m).get('type')=='state']
    evidence['state_samples']=len(states)
    evidence['mean_state_bytes']=sum(len(json.dumps(m).encode()) for m in states)/max(1,len(states))
    evidence['max_state_bytes']=max((len(json.dumps(m).encode()) for m in states),default=0)
    evidence['monitor_target_hz']=5
    evidence['physical_controller_access']=False
    browser.close()
(out/'browser-results.json').write_text(json.dumps(evidence,indent=2),encoding='utf-8')
print(json.dumps(evidence,indent=2))
