"""Exercise index.html against a Web Bluetooth double, no hardware required."""
from pathlib import Path
import shutil
from playwright.sync_api import sync_playwright

MOCK = r"""
window.framesSent = [];
const c = new EventTarget();
c.properties = {write:true,notify:true};
c.startNotifications = async () => {};
c.writeValueWithResponse = async (v) => {
  if (v.length > 20) throw new Error("MTU");
  framesSent.push(new TextDecoder().decode(v));
};
window.notify = text => {
  c.value = new DataView(new TextEncoder().encode(text).buffer);
  c.dispatchEvent(new Event('characteristicvaluechanged'));
};
const device = new EventTarget();
device.name = 'RobotArm';
device.gatt = {
  connected:false,
  async connect(){this.connected=true;return this;},
  disconnect(){this.connected=false;device.dispatchEvent(new Event('gattserverdisconnected'));},
  async getPrimaryService(uuid){
    if(uuid!==0xffe0) throw new Error("service");
    return {async getCharacteristic(id){if(id!==0xffe1) throw new Error("char");return c;}};
  }
};
Object.defineProperty(navigator,'bluetooth',{value:{requestDevice: async()=>device}});
"""

def run(browser):
    page=browser.new_page(viewport={"width":390,"height":844},has_touch=True)
    errors=[]
    page.on("pageerror",lambda e: errors.append(str(e)))
    page.on("dialog",lambda d:d.accept())
    page.route("https://**/*",lambda r:r.abort())
    page.add_init_script(MOCK)
    page.set_default_timeout(3000)
    page.route('http://localhost/',lambda r:r.fulfill(path=Path(__file__).resolve().parents[1]/'index.html'))
    page.goto('http://localhost/')
    def sent():
        return page.evaluate("framesSent")
    def expect(frame):
        page.wait_for_function("f=>framesSent.at(-1)===f",arg=frame)
    page.click('#btnConnect')
    expect('STATUS\n')
    page.evaluate(r"""notify('J1: 91 -> 95, O');notify('N\r\nJ6: 90 -> 90, OFF\r\n')""")
    assert page.locator('[data-ro="0"] .n').inner_text()=='91° → 95°'
    assert page.evaluate("document.documentElement.scrollWidth<=innerWidth")
    page.click('.joint:first-child button[data-d="1"]')
    expect('J1 92\n')
    page.check('#batch')
    page.eval_on_selector_all('#sliderList input',"""els => els.forEach(e=>{
      e.value=120;e.dispatchEvent(new Event('input'));
    })""")
    assert sent()[-1]=='J1 92\n'
    page.click('#apply')
    expect('120\n')
    assert ''.join(sent()[-2:])=='120,120,120,120,120,120\n'
    page.click('#tab-joystick')
    page.wait_for_timeout(300)
    assert page.evaluate("document.documentElement.scrollWidth<=innerWidth")
    session=page.context.new_cdp_session(page)
    def point(name,dx,dy):
        r=page.locator(name).bounding_box()
        return dict(x=r['x']+dx*r['width'],y=r['y']+dy*r['height'])
    a=point('#xy',0.8,0.22)
    b=point('#turn',0.9,0.5)
    def touch(kind,*pts):
        session.send('Input.dispatchTouchEvent',dict(type='touch'+kind,touchPoints=list(pts)))
    mark=len(sent())
    touch('Start',a)
    touch('Start',a,b)
    page.wait_for_timeout(240)
    joy=sent()[mark:]
    assert joy[0]=='J,0,0,0,0\n' and len(joy)>=4,joy
    assert all(int(n)>0 for n in joy[-1].split(',')[1:4]),joy
    touch('End')
    expect('J,0,0,0,0\n')
    n=len(sent())
    page.wait_for_timeout(210)
    assert len(sent())==n
    touch('Start',a)
    page.wait_for_timeout(100)
    page.evaluate("document.querySelector('#btnStop').click()")
    expect('STOP\n')
    touch('End')
    page.wait_for_timeout(210)
    assert sent()[-1]=='STOP\n'
    page.click('[data-joint="4"][data-step="-5"]')
    expect('J4 -5\n')
    page.wait_for_timeout(160)
    a=point("#xy",0.8,0.22)
    touch('Start',a)
    page.wait_for_timeout(100)
    assert sent()[-1].startswith("J,"), (a,sent(),page.locator("#feedback").inner_text())
    touch('Cancel')
    expect('STOP\n')
    page.click('#btnConnect')
    n=len(sent())
    page.wait_for_timeout(220)
    assert len(sent())==n
    assert not errors,errors
    print('PASS',sent())

if __name__=='__main__':
    with sync_playwright() as p:
        run(p.chromium.launch(executable_path=shutil.which('chromium')))
