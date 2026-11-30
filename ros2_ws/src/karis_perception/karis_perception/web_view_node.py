"""Shows ROS CompressedImage topics live in a web browser (MJPEG), e.g. the perception's
annotated image and the detector's masks on a computer without a screen (the Eskilstuna PC over ssh).

    ros2 run karis_perception web_view                     # http://<this computer>:8081/
    ros2 run karis_perception web_view --ros-args -p port:=8082 -p topics:="['/karis/viz/annotated/compressed']"
    ros2 launch karis_bringup perception.launch.py ... web_port:=8081

Pages: /  (all topics), /stream/<n> (MJPEG of topic n), /snapshot/<n>.jpg (one frame),
/averaged (on/off), /averaged/on, /averaged/off: the perception draws the averaged or the raw
part poses in its annotated image (its parameter annotate_averaged; the button on the page).
A topic is only subscribed while a browser shows it, so the perception only draws and encodes
its annotated image while someone watches. Anyone who can reach the port can watch.
"""
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import cv2
import numpy as np
import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

IMAGE_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
DEFAULT_TOPICS = ["/karis/viz/annotated/compressed", "/karis/viz/masks/compressed",
                  "/g1/head_camera/color/image_raw/compressed"]


class Feed:
    """Latest JPEG of one topic; subscribed while at least one browser watches."""

    def __init__(self, node, topic):
        self.node, self.topic = node, topic
        self.cond = threading.Condition()
        self.jpeg, self.seq, self.t_last = None, 0, 0.0
        self.times = []                  # receive times for the frame rate
        self.viewers, self.sub = 0, None

    def watch(self, on):
        with self.cond:
            self.viewers += 1 if on else -1
            want = self.viewers > 0
        if want and self.sub is None:
            self.sub = self.node.create_subscription(CompressedImage, self.topic, self._on, IMAGE_QOS)
            self.node.get_logger().info(f"watching {self.topic}")
        elif not want and self.sub is not None:
            self.node.destroy_subscription(self.sub)
            self.sub = None
            self.node.get_logger().info(f"nobody watches {self.topic}: unsubscribed")

    def _on(self, msg):
        data = bytes(msg.data)
        if "jpeg" not in msg.format.lower() and "jpg" not in msg.format.lower():
            img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)   # png etc.
            if img is None:
                return
            data = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
        now = time.monotonic()
        with self.cond:
            self.jpeg, self.t_last = data, now
            self.seq += 1
            self.times = [t for t in self.times if now - t < 2.0] + [now]
            self.cond.notify_all()

    def status(self):
        with self.cond:
            if self.jpeg is None:
                return "no image yet" if self.sub else "not subscribed"
            age = time.monotonic() - self.t_last
            fps = len(self.times) / 2.0 if age < 2.0 else 0.0
            return f"{fps:.1f} frames/s, last {age:.1f} s ago"


class PerceptionParam:
    """Reads / sets the perception's annotate_averaged parameter (from the HTTP threads)."""

    NAME = "annotate_averaged"

    def __init__(self, node, perception_node):
        ns = perception_node.rstrip("/")
        self.get_cli = node.create_client(GetParameters, f"{ns}/get_parameters")
        self.set_cli = node.create_client(SetParameters, f"{ns}/set_parameters")

    @staticmethod
    def _wait(cli, req, timeout=2.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        fut = cli.call_async(req)
        done = threading.Event()
        fut.add_done_callback(lambda _f: done.set())
        return fut.result() if done.wait(timeout) else None

    def get(self):
        res = self._wait(self.get_cli, GetParameters.Request(names=[self.NAME]))
        if res is None or not res.values or res.values[0].type != ParameterType.PARAMETER_BOOL:
            return None
        return res.values[0].bool_value

    def set(self, on):
        val = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=bool(on))
        res = self._wait(self.set_cli, SetParameters.Request(parameters=[Parameter(name=self.NAME, value=val)]))
        return res is not None and bool(res.results) and res.results[0].successful


def make_handler(feeds, param):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):           # quiet
            pass

        def _feed(self, part):
            try:
                return feeds[int(part)]
            except (ValueError, IndexError):
                self.send_error(404, "no such topic")
                return None

        def do_GET(self):
            path = urlparse(self.path).path.strip("/").split("/")
            if path == [""]:
                return self._index()
            if path[0] == "status":
                return self._text("\n".join(f"{i} {f.topic}: {f.status()}" for i, f in enumerate(feeds)))
            if path[0] == "averaged":
                if len(path) == 2 and path[1] in ("on", "off"):
                    if not param.set(path[1] == "on"):
                        return self.send_error(503, "perception not reachable")
                v = param.get()
                return self._text("unknown" if v is None else ("on" if v else "off"))
            if len(path) == 2 and path[0] == "stream":
                f = self._feed(path[1])
                return f and self._stream(f)
            if len(path) == 2 and path[0] == "snapshot":
                f = self._feed(path[1].split(".")[0])
                return f and self._snapshot(f)
            self.send_error(404)

        def _text(self, txt, ctype="text/plain"):
            body = txt.encode()
            self.send_response(200)
            self.send_header("Content-Type", f"{ctype}; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _index(self):
            items = "".join(
                f'<section><h2>{f.topic}</h2><p class="st" data-i="{i}">…</p>'
                f'<img src="/stream/{i}" alt="{f.topic}"></section>' for i, f in enumerate(feeds))
            self._text(f"""<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>KARIS live view</title>
<style>body{{font-family:system-ui,sans-serif;margin:16px;background:#111;color:#ddd}}
h1{{font-size:1.2rem}} h2{{font-size:1rem;margin:16px 0 4px;font-family:monospace}}
img{{max-width:100%;border:1px solid #444;background:#000}} .st{{margin:0 0 6px;font-size:.85rem;color:#9c9}}
button{{font:inherit;width:7.5em;padding:4px 0;margin-left:8px;text-align:center;background:#333;color:#ddd;border:1px solid #666;border-radius:4px;cursor:pointer}}
button.on{{background:#5a5a20;border-color:#cc6}}</style>
</head><body><h1>KARIS live view</h1>
<p>Part poses drawn: <button id="avg" onclick="toggleAvg()">…</button>
<span style="font-size:.85rem;color:#999">(published poses are always averaged)</span></p>{items}
<script>let avg=null;
function showAvg(t){{const b=document.getElementById('avg');avg=t.trim();
b.textContent=avg==='on'?'averaged':avg==='off'?'raw':'unknown';b.className=avg==='on'?'on':''}}
async function toggleAvg(){{try{{showAvg(await (await fetch('/averaged/'+(avg==='on'?'off':'on'))).text())}}catch(e){{}}}}
fetch('/averaged').then(r=>r.text()).then(showAvg).catch(()=>{{}});
setInterval(async()=>{{try{{const t=(await (await fetch('/status')).text()).split('\\n');
document.querySelectorAll('.st').forEach(e=>{{const l=t[+e.dataset.i]||'';e.textContent=l.slice(l.indexOf(': ')+2)}})}}catch(e){{}}}},1000)</script>
</body></html>""", "text/html")

        def _snapshot(self, f):
            f.watch(True)
            try:
                with f.cond:
                    f.cond.wait_for(lambda: f.jpeg is not None, timeout=5.0)
                    jpeg = f.jpeg
            finally:
                f.watch(False)
            if jpeg is None:
                return self.send_error(503, f"no image on {f.topic}")
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(jpeg)))
            self.end_headers()
            self.wfile.write(jpeg)

        def _stream(self, f):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            f.watch(True)
            seq = -1
            try:
                while True:
                    with f.cond:
                        f.cond.wait_for(lambda: f.seq != seq, timeout=5.0)
                        if f.jpeg is None:
                            seq = f.seq                  # nothing yet: wait for the next frame
                            continue                     # (not a busy loop)
                        # a new frame, or after 5 s the last one again (notices a closed browser)
                        seq, jpeg = f.seq, f.jpeg
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                     + f"Content-Length: {len(jpeg)}\r\n\r\n".encode() + jpeg + b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass                                     # browser closed
            finally:
                f.watch(False)

    return Handler


class WebView(Node):
    def __init__(self):
        super().__init__("karis_web_view")
        self.port = int(self.declare_parameter("port", 8081).value)
        self.bind = str(self.declare_parameter("bind", "0.0.0.0").value)
        topics = list(self.declare_parameter("topics", DEFAULT_TOPICS).value)
        self.feeds = [Feed(self, t) for t in topics]
        self.param = PerceptionParam(self, str(self.declare_parameter(
            "perception_node", "/karis_pose_estimator").value))


def main(args=None):
    rclpy.init(args=args)
    node = WebView()
    server = ThreadingHTTPServer((node.bind, node.port), make_handler(node.feeds, node.param))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f"web view on http://{node.bind}:{node.port}/ for "
                           f"{[f.topic for f in node.feeds]} (open http://<this computer's address>:{node.port}/)")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
