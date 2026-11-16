"""operator/quest/vuer_app.py: the reconnect script injected into Vuer's page, run in node against a scripted
WebSocket (a server that is down for a long time, comes back, drops again); the injection of it and of the client
elements into index.html; what the elements rely on in the bundled 0.1.6 client; the server's scene."""
import json
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

from xr_camera_teleop.operator.quest.vuer_app import (ELEMENTS_JS, ENVIRONMENT_TAG, IMAGE_TAG, RAY_TAG, RECONNECT_DIAL_MS,
                                                     RECONNECT_JS, with_scripts)

REPO = Path(__file__).resolve().parents[2]
CLIENT_INDEX = next((REPO / "data" / "quest-env" / "lib").glob("python*/site-packages/vuer/client_build/index.html"),
                    None) if (REPO / "data" / "quest-env" / "lib").exists() else None
QUEST_PY = REPO / "data" / "quest-env" / "bin" / "python"

# Runs the injected script in a vm context whose WebSocket is a fake: each dial fails while `serverUp` is false.
# Timers are a manual queue, so "100 s down" is 100 dial periods, run instantly.
HARNESS = r"""
const vm = require('node:vm');
const src = require('node:fs').readFileSync(0, 'utf8').replace(/^<script>|<\/script>$/g, '');
const timers = []; let serverUp = false; const dials = [];
const later = (fn, ms) => { timers.push({ fn, ms }); return timers.length; };
class FakeNative {
  constructor(url, protocols) { this.url = url; this.readyState = 0; this.sent = []; dials.push(this);
    later(() => { if (serverUp) { this.readyState = 1; this.onopen && this.onopen({}); }
                       else { this.readyState = 3; this.onerror && this.onerror({});
                              this.onclose && this.onclose({ code: 1006, reason: '', wasClean: false }); } }, 0); }
  send(d) { this.sent.push(d); }
  close(code) { this.readyState = 3; this.onclose && this.onclose({ code: code || 1005, reason: '', wasClean: true }); }
  drop(withError) { this.readyState = 3; withError && this.onerror && this.onerror({});
                    this.onclose && this.onclose({ code: 1006, reason: 'gone', wasClean: false }); }
}
const window = { WebSocket: FakeNative };
const ctx = vm.createContext({ window, EventTarget, Event, MessageEvent, CloseEvent, DOMException,
  setTimeout: later,
  clearTimeout: (id) => { if (timers[id - 1]) timers[id - 1].fn = null; } });
vm.runInContext(src, ctx);
const run = (n) => { for (let i = 0; i < n; i++) { const t = timers.find((t) => t.fn); if (!t) return; const f = t.fn; t.fn = null; f(); } };
const delays = () => [...new Set(timers.filter((t) => t.ms > 0).map((t) => t.ms))];
const watch = (ws) => { const ev = []; ws.onopen = () => ev.push('open'); ws.onclose = (e) => ev.push('close:' + e.code);
  ws.onerror = () => ev.push('error'); ws.addEventListener('message', (e) => ev.push('message:' + e.data)); return ev; };
const out = {};

const ws = new window.WebSocket('wss://msi:8012', undefined);
out.instanceOf = ws instanceof window.WebSocket && window.WebSocket.OPEN === 1 && ws.CONNECTING === 0;
const ev = watch(ws);
run(200);                                // 100 dials failed (each: the attempt, then the 1 s wait), #101 pending
out.down = { dials: dials.length, state: ws.readyState, events: ev.slice(), delays: delays() };
let threw = false; try { ws.send('x'); } catch (e) { threw = e.name === 'InvalidStateError'; }
out.sendWhileDown = threw;
serverUp = true; run(2);
out.up = { state: ws.readyState, events: ev.slice() };
ws.send('init'); dials.at(-1).onmessage({ data: 'scene' });
out.traffic = { sent: dials.at(-1).sent, events: ev.slice() };
const before = dials.length; dials.at(-1).drop(true); run(10);
out.drop = { events: ev.slice(), newDials: dials.length - before };

serverUp = true;                                          // a drop the browser reports without an error event
const ws3 = new window.WebSocket('wss://msi:8012'); const ev3 = watch(ws3); run(2); dials.at(-1).drop(false);
out.quietDrop = ev3;
const ws4 = new window.WebSocket('wss://msi:8012'); const ev4 = watch(ws4); run(2); ws4.close(1000);
out.closedByClient = ev4;

serverUp = false;
const ws2 = new window.WebSocket('wss://msi:8012'); const ev2 = watch(ws2);
run(20); const n2 = dials.length; ws2.close(); run(20);
out.closedWhileDialling = { state: ws2.readyState, events: ev2, newDials: dials.length - n2 };
console.log(JSON.stringify(out));
"""


@pytest.fixture(scope="module")
def shim():
    if not shutil.which("node"):
        pytest.skip("needs node")
    r = subprocess.run(["node", "-e", HARNESS], input=RECONNECT_JS, capture_output=True, text=True, timeout=30)
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)


def test_long_outage_is_one_attempt_that_stays_connecting(shim):
    assert shim["instanceOf"]
    down = shim["down"]
    assert down["dials"] == 101 and down["state"] == 0          # CONNECTING the whole time
    assert down["events"] == []                                 # the client never sees a failed attempt
    assert down["delays"] == [RECONNECT_DIAL_MS]
    assert shim["sendWhileDown"]


def test_opens_when_the_server_is_back_and_is_transparent_after(shim):
    assert shim["up"] == {"state": 1, "events": ["open"]}
    assert shim["traffic"]["sent"] == ["init"] and shim["traffic"]["events"][-1] == "message:scene"
    drop = shim["drop"]
    assert drop["events"][-2:] == ["error", "close:1006"]       # the client sees the real drop and retries itself
    assert drop["newDials"] == 0                                # an opened wrapper never re-dials on its own


def test_every_drop_reaches_the_client_as_error_then_close(shim):
    # the 0.1.6 client retries only on `error`; Chrome reports a server that exits as close 1006 alone
    assert shim["quietDrop"] == ["open", "error", "close:1006"]
    assert shim["closedByClient"] == ["open", "close:1000"]    # a close the client asked for stays a plain close


def test_close_while_dialling_stops_quietly(shim):
    assert shim["closedWhileDialling"] == {"state": 3, "events": [], "newDials": 0}


def test_injected_first_in_head():
    html = "<!DOCTYPE html><html><head><title>x</title></head><body><script src=a.js type=module></script></body>"
    out = with_scripts(html)
    assert out.startswith("<!DOCTYPE html><html><head>" + RECONNECT_JS + ELEMENTS_JS + "<title>")
    assert out.count("window.WebSocket = PatientWebSocket") == 1
    assert f"CONTRIB_COMPONENT_LIST['{IMAGE_TAG}']" in out and f"CONTRIB_COMPONENT_LIST['{RAY_TAG}']" in out
    with pytest.raises(RuntimeError):
        with_scripts("<html><body></body></html>")


@pytest.mark.skipif(CLIENT_INDEX is None, reason="needs data/quest-env (Vuer 0.1.6's bundled client)")
def test_bundled_client_page_takes_the_scripts():
    out = with_scripts(CLIENT_INDEX.read_text(encoding="utf-8"))
    assert out.index(RECONNECT_JS) < out.index(ELEMENTS_JS) < out.index('type="module"')   # before the bundle


@pytest.mark.skipif(CLIENT_INDEX is None, reason="needs data/quest-env (Vuer 0.1.6's bundled client)")
def test_bundled_client_has_what_the_elements_use():
    assets = CLIENT_INDEX.parent / "assets"
    entry = "".join(f.read_text(encoding="utf-8") for f in (assets / "entries").glob("pages_index.*.js"))
    # the globals are published in one statement, THREE before FIBER: ELEMENTS_JS installs on the FIBER assignment
    i_three, i_fiber = entry.find("window.THREE="), entry.find("window.FIBER=")
    assert 0 < i_three < i_fiber and "window.React=" in entry and "window.VUER=" in entry
    main = "".join(f.read_text(encoding="utf-8") for f in (assets / "chunks").glob("chunk-*.js"))
    assert ",CONTRIB_COMPONENT_LIST," in main and ",useSocket," in main             # exported: window.VUER
    assert "comp_list[Z]||CONTRIB_COMPONENT_LIST[Z]" in main                         # how a tag is resolved
    # why the client's own scene is replaced: its PerspectiveCamera is a virtual camera that renders off-screen
    # and then binds the default framebuffer, which would leave nothing for the headset
    assert "tag: PerspectiveCamera" in entry
    assert "this.spark.renderer.setRenderTarget(null)" in main


@pytest.mark.skipif(not QUEST_PY.exists(), reason="needs data/quest-env")
def test_server_scene_replaces_the_client_scene_without_cameras():
    code = ("import json; from xr_camera_teleop.operator.quest.vuer_app import quest_scene, image_plane, ray;"
            "from vuer.schemas import Head;"
            "s = quest_scene(Head(key='head'))._serialize();"
            "print(json.dumps({'tag': s['tag'], 'bg': [e['tag'] for e in s['bgChildren']],"
            " 'img': image_plane(key='i', src=b'x', seq=3)._serialize()['tag'], 'ray': ray(key='r')._serialize()['tag']}))")
    r = subprocess.run([str(QUEST_PY), "-c", code], capture_output=True, text=True, timeout=60, cwd=REPO)
    assert r.returncode == 0, r.stderr
    out = json.loads(r.stdout)
    assert out == {"tag": "Scene", "bg": [ENVIRONMENT_TAG, "Head"], "img": IMAGE_TAG, "ray": RAY_TAG}


# Exercise the registered components with general 4x4 matrix math, without browser/WebGL or live services.
# Python builds the runtime eye/viewer poses and independently projects every image corner into each eye.
ELEMENT_HARNESS = r"""
const vm = require('node:vm');
const input = JSON.parse(require('node:fs').readFileSync(0, 'utf8'));
const src = input.script.replace(/^<script>|<\/script>$/g, '');
class Matrix {
  constructor() { this.elements = [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]; }
  fromArray(a) { this.elements=Array.from(a); return this; }
  compose(v,q,s) { this.elements=[s.x,0,0,0, 0,s.y,0,0, 0,0,s.z,0, v.x,v.y,v.z,1]; return this; }
  copy(m) { return this.fromArray(m.elements); }
  invert() {
    const rows=Array.from({length:4},(_,r)=>Array.from({length:8},(_,c)=>c<4?this.elements[4*c+r]:+(c-4===r)));
    for(let c=0;c<4;c++) {
      let k=c; for(let r=c+1;r<4;r++) if(Math.abs(rows[r][c])>Math.abs(rows[k][c])) k=r;
      [rows[c],rows[k]]=[rows[k],rows[c]];
      const pivot=rows[c][c]; rows[c]=rows[c].map(v=>v/pivot);
      for(let r=0;r<4;r++) if(r!==c) { const f=rows[r][c]; rows[r]=rows[r].map((v,i)=>v-f*rows[c][i]); }
    }
    this.elements=Array.from({length:16},(_,i)=>rows[i%4][4+Math.floor(i/4)]); return this;
  }
  multiplyMatrices(a,b) {
    const x=a.elements,y=b.elements;
    this.elements=Array.from({length:16},(_,i)=>{
      const r=i%4,c=Math.floor(i/4); let v=0; for(let k=0;k<4;k++) v+=x[k*4+r]*y[c*4+k]; return v;
    }); return this;
  }
  multiply(m) { return this.multiplyMatrices(this,m); }
  premultiply(m) { return this.multiplyMatrices(m,this); }
}
class Vector {
  constructor(x=0,y=0,z=0) { Object.assign(this,{x,y,z}); }
  setFromMatrixPosition(m) { this.x=m.elements[12]; this.y=m.elements[13]; this.z=m.elements[14]; return this; }
  applyMatrix4(m) {
    const e=m.elements,x=this.x,y=this.y,z=this.z,w=e[3]*x+e[7]*y+e[11]*z+e[15];
    this.x=(e[0]*x+e[4]*y+e[8]*z+e[12])/w;this.y=(e[1]*x+e[5]*y+e[9]*z+e[13])/w;
    this.z=(e[2]*x+e[6]*y+e[10]*z+e[14])/w;return this;
  }
}
class Quaternion { setFromEuler() { return this; } }
class Texture { constructor() { this.image={};this.offset={set(){}};this.repeat={set(){}}; } }
let effects=[],frames=[],mesh;
const gl={alpha:1,getClearAlpha(){return this.alpha},setClearAlpha(a){this.alpha=a},xr:{isPresenting:true}};
const scene={background:'opaque'};
const React={createElement:(type,props,...children)=>({type,props,children}),
  useMemo:fn=>fn(),useCallback:fn=>fn,useEffect:fn=>{},useLayoutEffect:fn=>effects.push(fn),
  useRef:value=>({current:value===null ? mesh : value})};
const FIBER={useThree:fn=>fn({gl,scene}),useFrame:fn=>frames.push(fn)};
const VUER={CONTRIB_COMPONENT_LIST:{},useSocket:()=>({uplink:{publish(){}}})};
const THREE={Matrix4:Matrix,Vector3:Vector,Quaternion,Euler:class{},Texture};
const window={React,FIBER,THREE,VUER};
vm.runInNewContext(src,{window,console});
const components=VUER.CONTRIB_COMPONENT_LIST;
components.XrtEnvironment(); const cleanup=effects.pop()();
const env={background:scene.background,alpha:gl.alpha};
cleanup(); env.restoredBackground=scene.background; env.restoredAlpha=gl.alpha;
function render(c) {
  gl.xr.isPresenting=c.xr!==false;
  effects=[];frames=[];let layer;
  mesh={matrixWorld:new Matrix(),layers:{set(n){layer=n}}};
  const views=c.eyes.map(e=>({matrix:new Matrix().fromArray(e.local),matrixWorld:new Matrix().fromArray(e.world),
    projectionMatrix:new Matrix().fromArray(e.projection)}));
  gl.xr.getCamera=()=>({matrixWorld:new Matrix().fromArray(c.union),cameras:views});
  gl.xr.getFrame=()=>c.noViewer?null:{getViewerPose:()=>({transform:{matrix:c.viewer}})};
  gl.xr.getReferenceSpace=()=>({});
  components.XrtImage({_key:'robot',aspect:c.aspect,height:c.height,distanceToCamera:1,layers:1,...c.props});
  effects.forEach(fn=>fn()); frames.forEach(fn=>fn());
  mesh.onBeforeRender(gl,scene,views[0]);
  const first=mesh.matrixWorld.elements.slice();
  mesh.onBeforeRender(gl,scene,views.at(-1));
  return {matrix:mesh.matrixWorld.elements,first,layer,visible:mesh.visible,culled:mesh.frustumCulled};
}
console.log(JSON.stringify({env,cases:input.cases.map(render)}));
"""


def matrix_list(m):
    return m.T.ravel().tolist()


def camera_case(*, fit="contain", position=(0.40, -0.24, 0), aspect=1.6, height=0.28,
                narrow=False, cant=False, moving=False, inline=False, no_viewer=False):
    from xr_camera_teleop.fullbody.frames import rot_x, rot_y, rot_z
    head, rig = np.eye(4), np.eye(4)
    head[:3, 3] = [3, 1.6, -0.4]
    if moving:
        head[:3, :3] = rot_y(0.7) @ rot_x(-0.3) @ rot_z(0.2)
        rig[:3, :3] = rot_y(-0.4)
        rig[:3, 3] = [-2, 0.3, 1]
    world_head = rig @ head
    eyes = []
    for i, offset in enumerate((-0.036, 0.036)):
        local_eye = np.eye(4)
        local_eye[0, 3] = offset
        local_eye[2, 3] = 0.015  # viewer origin need not lie on the eyes' depth plane
        if cant:
            local_eye[:3, :3] = rot_y(0.12 if i else -0.12)
        eye = head @ local_eye
        proj = np.zeros((4, 4))
        proj[0, 0], proj[1, 1] = ((2.2, 2.4) if narrow else (0.85, 1.0 + 0.15 * i))
        proj[0, 2], proj[1, 2] = ((-0.30, 0.12) if i else (0.24, -0.15))
        near, far = 0.05, 100
        proj[2, 2], proj[2, 3], proj[3, 2] = -(far + near) / (far - near), -2 * far * near / (far - near), -1
        eyes.append(dict(local=matrix_list(eye), world=matrix_list(rig @ eye), projection=matrix_list(proj)))
    # Deliberately shifted stereo union/culling viewpoint, as in three's setProjectionFromUnion.
    union = world_head.copy()
    union[:3, 3] += world_head[:3, :3] @ [0.11, 0, 0.19]
    if inline:
        eyes = [dict(eyes[0], local=matrix_list(head), world=matrix_list(world_head))]
    return dict(viewer=matrix_list(head), union=matrix_list(union), eyes=eyes,
                aspect=aspect, height=height, xr=not inline, noViewer=no_viewer,
                props=dict(fit=fit, position=position), expected_head=matrix_list(world_head))


@pytest.fixture(scope="module")
def elements():
    if not shutil.which("node"):
        pytest.skip("needs node")
    cases = {
        "corner": camera_case(),
        "right": camera_case(),
        "centered": camera_case(position=(0, 0, 0), height=0.45),
        "moving": camera_case(moving=True),
        "canted": camera_case(cant=True, narrow=True, moving=True),
        "narrow": camera_case(narrow=True),
        "wide": camera_case(narrow=True, aspect=32 / 9),
        "portrait": camera_case(narrow=True, aspect=9 / 16),
        "inline": camera_case(inline=True, narrow=True),
        "inline_right": camera_case(inline=True, narrow=True),
        "fallback": camera_case(no_viewer=True),
        "immersive": camera_case(fit="cover"),
        "world": camera_case(fit="fixed", position=(1, 2, 3)),
    }
    cases["world"]["props"]["frame"] = "world"
    for name in ("right", "inline_right"):
        cases[name]["props"]["layers"] = 2
    r = subprocess.run(["node", "-e", ELEMENT_HARNESS],
                       input=json.dumps(dict(script=ELEMENTS_JS, cases=list(cases.values()))),
                       capture_output=True, text=True, timeout=30)
    assert r.returncode == 0, r.stderr
    out = json.loads(r.stdout)
    out["cases"] = {name: dict(result, input=case) for (name, case), result in zip(cases.items(), out["cases"])}
    return out


def matrix(a):
    return np.asarray(a).reshape(4, 4).T


def test_environment_leaves_transparent_pixels_for_quest_passthrough(elements):
    assert elements["env"] == {"background": None, "alpha": 0, "restoredBackground": "opaque", "restoredAlpha": 1}


@pytest.mark.parametrize("name", ["corner", "centered", "moving"])
def test_camera_uses_true_viewer_pose_and_preserves_readable_size(elements, name):
    result = elements["cases"][name]
    c = result["input"]
    pose = np.diag([c["height"] * c["aspect"], c["height"], 1, 1])
    pose[:3, 3] = [*c["props"]["position"][:2], -1]
    assert np.allclose(matrix(result["matrix"]), matrix(c["expected_head"]) @ pose)
    assert result["visible"] and not result["culled"] and result["layer"] == 1


@pytest.mark.parametrize("name", ["corner", "centered", "moving", "canted", "narrow", "wide", "portrait", "inline"])
def test_entire_camera_rectangle_fits_both_eye_frusta_with_margin(elements, name):
    result = elements["cases"][name]
    c, image = result["input"], matrix(result["matrix"])
    corners = np.array([[x, y, 0, 1] for x in (-0.5, 0.5) for y in (-0.5, 0.5)]).T
    for eye in c["eyes"]:
        clip = matrix(eye["projection"]) @ np.linalg.inv(matrix(eye["world"])) @ image @ corners
        assert np.all(clip[3] > 0)
        ndc = clip[:3] / clip[3]
        assert np.max(np.abs(ndc[:2])) <= 0.82 + 1e-9  # 9% of viewport on every side
        assert np.max(np.abs(ndc[2])) <= 1
    h, w = np.linalg.norm(image[:3, 1]), np.linalg.norm(image[:3, 0])
    assert 0 < h <= c["height"] + 1e-9
    assert w / h == pytest.approx(c["aspect"])
    assert result["matrix"] == pytest.approx(result["first"])  # same window in both eye draw calls
    local = np.linalg.inv(matrix(c["expected_head"])) @ image
    assert -1e-9 <= local[0, 3] <= c["props"]["position"][0] + 1e-9
    assert c["props"]["position"][1] - 1e-9 <= local[1, 3] <= 1e-9
    if name == "narrow":
        assert h == pytest.approx(c["height"])  # pull inward before reducing readable size
        assert local[0, 3] < c["props"]["position"][0]


def test_midpoint_fallback_and_world_panel_do_not_follow_stereo_culling_camera(elements):
    result = elements["cases"]["fallback"]
    c = result["input"]
    expected = matrix(c["expected_head"])
    expected[2, 3] += 0.015  # fallback uses actual eye midpoint if runtime viewer pose is unavailable
    pose = np.diag([c["height"] * c["aspect"], c["height"], 1, 1])
    pose[:3, 3] = [0.40, -0.24, -1]
    assert np.allclose(matrix(result["matrix"]), expected @ pose)
    world = elements["cases"]["world"]
    assert matrix(world["matrix"])[:3, 3] == pytest.approx([1, 2, 3])
    assert world["layer"] == 0 and world["culled"]


def test_stereo_layers_share_identical_window_and_inline_hides_only_right_image(elements):
    cases = elements["cases"]
    assert cases["right"]["matrix"] == pytest.approx(cases["corner"]["matrix"])
    assert cases["right"]["layer"] == 2 and cases["right"]["visible"]
    assert cases["inline"]["layer"] == 0 and cases["inline"]["visible"]
    assert cases["inline_right"]["layer"] == 0 and not cases["inline_right"]["visible"]


def test_optional_immersive_covers_both_eye_viewports_without_stretching(elements):
    result = elements["cases"]["immersive"]
    c, image = result["input"], matrix(result["matrix"])
    assert np.linalg.norm(image[:3, 0]) / np.linalg.norm(image[:3, 1]) == pytest.approx(c["aspect"])
    for eye in c["eyes"]:
        # Intersect rays through every viewport corner with the head-locked image plane.
        inverse = np.linalg.inv(matrix(eye["projection"]) @ np.linalg.inv(matrix(eye["world"])) @ image)
        for x in (-1, 1):
            for y in (-1, 1):
                a, b = inverse @ [x, y, -1, 1], inverse @ [x, y, 1, 1]
                a, b = a[:3] / a[3], b[:3] / b[3]
                point = a + (b - a) * (-a[2] / (b[2] - a[2]))
                assert max(abs(point[:2])) <= 0.5 + 1e-9
    assert result["matrix"] == pytest.approx(result["first"])
